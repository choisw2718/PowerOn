"""Encoder diagnostics and Wi-Fi speed control for the dual rear drivetrain."""

import math
import queue
import select
import subprocess
import sys
import threading
import time

from hardware import PARAMETERS
from vehicle.drive_data import event
from .keyboard import KeyboardInput, STEERING_STEP_DEGREES, clamp


MAX_STEER_DEG = PARAMETERS["lidar"]["max_center_steer_deg"]
RENEW_INTERVAL_S = 0.1
KEYBOARD_INPUT_LEASE_S = 1.0
DEFAULT_TELEMETRY_HZ = 20
COAST_CAPTURE_S = 1.5


class RearSession:
    def __init__(self, controller):
        self.controller = controller
        self.pending = bytearray(controller.initial_data)
        self.telemetry_interval = None
        self.next_telemetry = 0.0
        self.telemetry_sent = None

    def _take_reply(self, expected):
        while b"\n" in self.pending:
            raw, _, self.pending = self.pending.partition(b"\n")
            line = raw.decode("utf-8", errors="replace").strip()
            if line.startswith("TELEMETRY "):
                self.telemetry_sent = None
            if line.startswith("ERR "):
                raise RuntimeError(line)
            if line.startswith(expected):
                return line
        return None

    def _read_chunk(self):
        chunk = self.controller.socket.recv(512)
        if not chunk:
            raise ConnectionError("Nano disconnected during rear drive command.")
        self.pending.extend(chunk)

    def receive(self, expected, timeout=0.2):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            line = self._take_reply(expected)
            if line is not None:
                return line
            try:
                self._read_chunk()
            except TimeoutError:
                continue
        raise TimeoutError(f"No reply ({expected}) from Nano.")

    def enable_telemetry(self, summary, rate):
        if rate and "telemetry=1" in summary.split():
            self.telemetry_interval = 1 / rate

    def poll_telemetry(self):
        if self.telemetry_interval is None:
            return
        now = time.monotonic()
        sock = self.controller.socket
        if self.telemetry_sent is not None:
            self._take_reply("TELEMETRY ")
            if self.telemetry_sent is not None and select.select([sock], [], [], 0)[0]:
                self._read_chunk()
                self._take_reply("TELEMETRY ")
            if self.telemetry_sent is not None:
                if now - self.telemetry_sent > 0.5:
                    self.telemetry_interval = None
                    event("telemetry_paused", reason="reply_timeout")
                    print("Nano telemetry timed out. Command logging continues.")
                return
        if now >= self.next_telemetry and self.controller.try_send_optional("TELEMETRY"):
            self.telemetry_sent = time.monotonic()
            self.next_telemetry = now + self.telemetry_interval

    def capture_until(self, deadline):
        while (remaining := deadline - time.monotonic()) > 0:
            if self.telemetry_interval is None:
                time.sleep(remaining)
                return
            self.poll_telemetry()
            time.sleep(min(remaining, 0.01))

    def send(self, command, expected):
        self.controller.send(command)
        return self.receive(expected)

    def select_steering(self, mode):
        command = f"STEERING {mode}"
        self.controller.send(command)
        reply = self.receive("OK STEERING ", timeout=3.0)
        if reply != f"OK {command}":
            raise RuntimeError(f"Unexpected steering acknowledgement: {reply}")
        print(reply)

    def read_status(self, summary=None):
        if summary is None:
            summary = self.receive("STATUS ", timeout=2.0)
        if "mode=dual_rear" not in summary.split():
            raise RuntimeError("Rear drive requires PowerOnNano firmware in dual rear mode.")
        left = self.receive("REAR left ", timeout=2.0)
        right = self.receive("REAR right ", timeout=2.0)
        steering = self.receive("STEERING ", timeout=2.0)
        return summary, left, right, steering

    def status(self):
        self.controller.send("STATUS")
        report = self.read_status()
        print(*report, sep="\n")
        return report[0]


ENCODER_TEST_PROMPT = "Rear encoder test (raw x4 counts). Turn each wheel by hand. Ctrl+C to stop."
NANO_USB_ID = (0x2341, 0x8057)
NANO_BOOTLOADER_USB_ID = (0x2341, 0x0057)


def print_encoder_counts(left_count, left_invalid, right_count, right_invalid):
    print(f"LEFT count={left_count:>8}  invalid={left_invalid}  |  "
          f"RIGHT count={right_count:>8}  invalid={right_invalid}", flush=True)


def display_encoder_sample(line: str) -> None:
    left_count, left_invalid, right_count, right_invalid = map(int, line.split()[1:])
    print_encoder_counts(left_count, left_invalid, right_count, right_invalid)


def monitor_encoder_bench(session: RearSession) -> None:
    print(ENCODER_TEST_PROMPT)
    while True:
        session.controller.send("ENCODERS")
        display_encoder_sample(session.receive("ENCODERS ", timeout=3.0))
        time.sleep(0.5)


def monitor_encoders(session: RearSession) -> None:
    print(ENCODER_TEST_PROMPT)
    while True:
        _, left, right, _ = session.read_status()
        readings = []
        for side, line in (("left", left), ("right", right)):
            fields = dict(token.split("=", 1) for token in line.split()[2:] if "=" in token)
            try:
                count = int(fields["count"])
                invalid = int(fields["invalid"])
            except (KeyError, ValueError) as error:
                raise RuntimeError(f"Invalid {side} encoder reading: {line}") from error
            readings.extend((count, invalid))
        print_encoder_counts(*readings)
        time.sleep(0.5)
        session.controller.send("STATUS")


def _select_encoder_usb_port(comports) -> str | None:
    while True:
        ports = sorted(comports(), key=lambda item: item.device)
        nano_ports = [item for item in ports if (item.vid, item.pid) == NANO_USB_ID]
        if len(nano_ports) == 1:
            return nano_ports[0].device

        print("Multiple Nano 33 IoT boards found." if nano_ports else "No Nano 33 IoT in sketch mode found.")
        if ports:
            print("Detected serial ports")
        choices = {}
        for item in ports:
            if (item.vid, item.pid) == NANO_BOOTLOADER_USB_ID:
                print(f"  {item.device} - Nano 33 IoT bootloader. Press RESET once, then rescan.")
                continue
            number = str(len(choices) + 1)
            choices[number] = item.device
            print(f"  {number}. {item.device} - {item.description}")

        if not sys.stdin.isatty():
            raise RuntimeError("Connect one Nano 33 IoT in sketch mode or pass --encoder-usb COMn.")
        port_prompt = "Port number, " if choices else ""
        choice = input(f"{port_prompt}Enter to rescan or Q to quit > ").strip().lower()
        if choice == "q":
            return None
        if choice in choices:
            return choices[choice]
        if choice:
            print("Choose a listed port number.")


def _read_usb_encoders(connection) -> str:
    connection.write(b"?")
    deadline = time.monotonic() + 5.0
    pending = bytearray()
    while time.monotonic() < deadline:
        pending.extend(connection.readline(128))
        if not pending.endswith(b"\n"):
            continue
        line = pending.decode("utf-8", errors="replace").strip()
        pending.clear()
        if line.startswith("ERR Encoder test"):
            raise RuntimeError(line)
        if line.startswith("ENCODERS "):
            return line
    raise TimeoutError("No USB encoder reply. Check the port and the PowerOnNano sketch.")


def _usb_encoder_worker(port: str) -> None:
    from serial import Serial

    opening = True
    try:
        with Serial(port, 115200, timeout=0.2, write_timeout=1.0) as connection:
            opening = False
            print("OPEN", flush=True)
            while True:
                print(_read_usb_encoders(connection), flush=True)
                time.sleep(0.5)
    except (KeyboardInterrupt, BrokenPipeError):
        pass
    except (OSError, RuntimeError) as error:
        operation = "opening USB port" if opening else "reading USB encoders"
        status = "TIMEOUT" if isinstance(error, TimeoutError) else "ERR"
        print(f"{status} {operation}: {error}", flush=True)


def _collect_usb_output(stream, replies) -> None:
    try:
        with stream:
            for line in stream:
                replies.put(line.strip())
    finally:
        replies.put(None)


def _monitor_usb_port(port: str) -> None:
    # Windows can block in GetCommState before pyserial's read timeout applies.
    worker = subprocess.Popen(
        [sys.executable, "-X", "utf8", "-c",
         "import sys; from vehicle.manual_control.rear_drive import _usb_encoder_worker; "
         "_usb_encoder_worker(sys.argv[1])", port],
        stdout=subprocess.PIPE, text=True, encoding="utf-8", errors="replace",
    )
    replies = queue.Queue()
    reader = threading.Thread(target=_collect_usb_output, args=(worker.stdout, replies), daemon=True)
    opening = True
    try:
        reader.start()
        while True:
            try:
                line = replies.get(timeout=6.0)
            except queue.Empty:
                stage = "Opening or configuring the USB port" if opening else "USB serial I/O"
                raise TimeoutError(f"{stage} stalled. Reconnect the Nano and try again.") from None
            if line is None:
                raise OSError("The USB encoder reader exited.")
            if line == "OPEN":
                opening = False
                print(ENCODER_TEST_PROMPT, flush=True)
            elif line.startswith("ENCODERS "):
                display_encoder_sample(line)
            elif line.startswith("TIMEOUT "):
                raise TimeoutError(line[8:])
            elif line.startswith("ERR "):
                raise OSError(line[4:])
    finally:
        if worker.poll() is None:
            worker.terminate()
        try:
            worker.wait(timeout=0.5)
        except subprocess.TimeoutExpired:
            pass  # The Windows driver may still be cancelling the device request.


def run_usb_encoder_test(port: str) -> int:
    try:
        from serial.tools.list_ports import comports
    except ImportError:
        print("USB encoder test requires pyserial. Install it with: python -m pip install pyserial")
        return 1

    automatic = not port
    try:
        while True:
            if automatic:
                port = _select_encoder_usb_port(comports)
                if port is None:
                    return 0
            print(f"Opening USB encoder port {port}...", flush=True)
            try:
                _monitor_usb_port(port)
            except OSError as error:
                print(f"Encoder test error on {port}: {error}")
                if not isinstance(error, TimeoutError):
                    print("Check the USB cable and close any Serial Monitor or other window using the port.")
                if not automatic or not sys.stdin.isatty():
                    return 1
                if input("Enter to rescan and retry or Q to quit > ").strip().lower() == "q":
                    return 0
    except (EOFError, KeyboardInterrupt):
        print("\nEncoder test stopped.")
        return 0
    except (OSError, RuntimeError, ValueError) as error:
        print(f"Encoder test error: {error}")
        return 1


def run_rear_drive(controller, args):
    session = RearSession(controller)
    summary = session.receive("STATUS ", timeout=2.0)
    if "mode=encoder_bench" in summary.split():
        if not args.encoder_test:
            raise RuntimeError("Nano is running the encoder bench firmware. Use --encoder-test.")
        if "watchdog_reset=1" in summary.split():
            print("Nano reports a watchdog reset.")
        monitor_encoder_bench(session)
        return
    session.read_status(summary)  # Greeting report. WifiController also requested STATUS.
    if args.encoder_test:
        monitor_encoders(session)
        return
    summary, *_ = session.read_status()
    if not args.rear_status:
        session.select_steering(args.steering)
        session.enable_telemetry(summary, getattr(args, "telemetry_hz", DEFAULT_TELEMETRY_HZ))
    if args.rear_status:
        session.status()
    elif args.rear_test:
        side, duty = args.rear_test
        session.poll_telemetry()
        session.send(f"DUAL TEST {side} {float(duty):.3f}", "OK DUAL TEST")
        wait = COAST_CAPTURE_S if session.telemetry_interval is not None else 0.35
        session.capture_until(time.monotonic() + wait)
        session.status()
    else:
        session.send(f"STEER {args.rear_steer:.3f}", "OK")
        session.capture_until(time.monotonic() + 0.5)
        session.send("DUAL ARM", "OK DUAL ARM")
        command = f"SPEED {args.rear_speed:.4f} {args.rear_steer:.3f}"
        start = time.monotonic()
        deadline = start + args.rear_duration
        samples = []
        while time.monotonic() < deadline:
            started = time.monotonic()
            samples.append((started - start, session.send(command, "OK SPEED")))
            session.capture_until(min(deadline, started + RENEW_INTERVAL_S))
        session.send("STOP", "OK STOP")
        if session.telemetry_interval is not None:
            session.capture_until(time.monotonic() + COAST_CAPTURE_S)
        for elapsed, sample in samples:
            print(f"{elapsed:.3f}s {sample}")
        if "fault=none" not in session.status().split():
            raise RuntimeError("Nano latched a dual rear drive fault.")


def run_rear_keyboard(session: RearSession, summary: str) -> None:
    fields = dict(token.split("=", 1) for token in summary.split() if "=" in token)
    limit_mmps = 0
    if fields.get("ready") == "1":
        try:
            limit_mps = float(fields["max_mps"])
            if not math.isfinite(limit_mps) or limit_mps <= 0:
                raise ValueError
            limit_mmps = math.floor(limit_mps * 1000 + 1e-6)
        except (KeyError, ValueError, OverflowError) as error:
            raise RuntimeError("Nano reported an invalid rear speed limit.") from error
    step_mmps = max(1, min(20, limit_mmps // 5))
    print("Dual rear: W/S adjust speed (repeat to drive), A/D steer, C center.")
    print("Space/X stop, I/0/- stop and center, R status, N network, P ping, Q/Esc exit.")
    print("M: mark an event for matching a video or annotating the run.")
    if not limit_mmps:
        print("Rear motor output is locked until the Nano has a calibrated drive profile.")

    speed_mmps = 0
    steer = 0.0
    mark = 0
    next_update = input_expires = 0.0
    with KeyboardInput() as keyboard:
        while not session.controller.stop_event.is_set():
            key = keyboard.read(0.01 if session.telemetry_interval is not None else 0.02)
            if key in ("", "q", "Q", "\x1b"):
                if session.telemetry_interval is not None:
                    session.send("IDLE", "OK IDLE")
                    session.capture_until(time.monotonic() + COAST_CAPTURE_S)
                return
            key = key.lower() if key is not None else None
            now = time.monotonic()
            if speed_mmps and now >= input_expires:
                session.send("STOP", "OK STOP")
                speed_mmps = 0

            if key in ("w", "s") and limit_mmps:
                step = step_mmps if key == "w" else -step_mmps
                target = clamp(speed_mmps + step, -limit_mmps, limit_mmps)
                if speed_mmps and speed_mmps * target <= 0:
                    session.send("STOP", "OK STOP")
                    speed_mmps = 0
                else:
                    if not speed_mmps:
                        try:
                            session.send("DUAL ARM", "OK DUAL ARM")
                        except RuntimeError as error:
                            print(error)
                            continue
                    speed_mmps = target
                    input_expires = now + KEYBOARD_INPUT_LEASE_S
                    next_update = now
            elif key in ("a", "d", "c"):
                step = STEERING_STEP_DEGREES if key == "a" else -STEERING_STEP_DEGREES
                steer = 0.0 if key == "c" else clamp(steer + step, -MAX_STEER_DEG, MAX_STEER_DEG)
                if speed_mmps:
                    next_update = now
                else:
                    session.send(f"STEER {steer:.1f}", "OK")
            elif key in ("x", " "):
                session.send("STOP", "OK STOP")
                speed_mmps = 0
            elif key in ("i", "0", "-"):
                session.send("IDLE", "OK IDLE")
                speed_mmps = 0
                steer = 0.0
            elif key == "r":
                session.status()
            elif key == "n":
                print(session.send("NETWORK", "NETWORK "))
            elif key == "p":
                print(session.send("PING", "PONG "))
            elif key == "l":
                print(session.send("SENSORS", "SENSORS "))
            elif key == "m":
                mark += 1
                event("operator_mark", number=mark)
                print(f"Drive mark {mark}")

            if speed_mmps and now >= next_update:
                session.send(f"SPEED {speed_mmps / 1000:.3f} {steer:.1f}", "OK SPEED")
                next_update = now + RENEW_INTERVAL_S
            session.poll_telemetry()
