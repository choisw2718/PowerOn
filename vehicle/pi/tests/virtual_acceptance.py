"""Run the production Pi process and PC client against POSIX virtual devices.

Execute with the Pi requirements installed from the repository root.
"""

from contextlib import contextmanager, redirect_stdout
import io
import json
import mmap
import os
from pathlib import Path
import secrets
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
from unittest.mock import patch

from vehicle.remote.calibration import measure_rear, measure_steering
from vehicle.remote.client import VehicleClient

from .virtual_devices import VirtualDevices, pty


def require(condition, detail):
    if not condition:
        raise AssertionError(detail)


def wait_for(check, timeout=2):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        result = check()
        if result:
            return result
        time.sleep(0.02)
    raise AssertionError(f"timed out waiting for {check.__name__}")


def reject(action, message):
    try:
        action()
    except RuntimeError as error:
        require(message in str(error), str(error))
    else:
        raise AssertionError(f"request was accepted; expected {message}")


class SimulatedAdsBus:
    def __init__(self, bus):
        require(bus == 1, "incorrect I²C bus")
        with Path(os.environ["POWERON_ACCEPTANCE_IR_FILE"]).open("rb") as stream:
            self.source = mmap.mmap(stream.fileno(), 1, access=mmap.ACCESS_READ)

    def write_i2c_block_data(self, address, register, data):
        require((address, register) == (0x48, 1), "incorrect ADS1115 device or config register")
        value, = struct.unpack(">H", bytes(data))
        self.channel = ((value >> 12) & 7) - 4
        require(0 <= self.channel < 3, "incorrect ADS1115 channel")
        self.mode = self.source[0:1]
        if self.mode == b"M":
            raise OSError("simulated I²C interruption")

    def read_i2c_block_data(self, address, register, length):
        require(address == 0x48 and length == 2, "incorrect ADS1115 query")
        if register == 1:
            return [0x80, 0]
        require(register == 0, "incorrect ADS1115 conversion register")
        distance = (305, 140 if self.mode == b"N" else 750, 305)
        fraction = (1 / distance[self.channel] - 1 / 800) / (1 / 100 - 1 / 800)
        volts = 0.4 + fraction * (2.6 - 0.4)
        return list(struct.pack(">h", round(volts * 4000)))

    def close(self):
        self.source.close()


def service_with_virtual_adc():
    from vehicle.pi.__main__ import main

    sys.argv.pop(1)
    with patch("smbus2.SMBus", SimulatedAdsBus):
        return main()


def settings(folder, devices, library, commissioned):
    config = folder / "vehicle.toml"
    config.write_text(f'''commissioned = {str(commissioned).lower()}
wheelbase_m = 0.14
rear_track_m = 0.15
max_center_mps = 0.15
ir_enabled = true

[rear]
port = "{devices.ports["rear"]}"
baud = 38400
left_m_per_count = 0.0005
right_m_per_count = -0.0005
max_wheel_mps = 0.25

[steering]
port = "{devices.ports["steering"]}"
baud = 115200
center_tick = 2000
left_tick = 2227
right_tick = 1773

[lidar]
port = "{devices.ports["lidar"]}"
sensor_ahead_m = 0.066
body_width_m = 0.23
front_m = 0.15
rear_m = 0.15
turn_radius_m = 0.4
stop_distance_m = 0.30
acceleration_mps2 = 0.60
deceleration_mps2 = 0.55
lateral_mps2 = 0.32
delay_ms = 180

[ir]
library = "{library}"
corridor_mm = 610
left_curve = [[100, 2.6], [800, 0.4]]
front_curve = [[100, 2.6], [800, 0.4]]
right_curve = [[100, 2.6], [800, 0.4]]
''', encoding="utf-8")
    return config


class Acceptance:
    def __init__(self, folder, devices, library, ir_signal):
        self.folder, self.devices, self.library = folder, devices, library
        self.ir_signal = ir_signal
        self.token = secrets.token_hex(24)
        self.env = dict(os.environ, POWERON_PI_TOKEN=self.token, POWERON_ACCEPTANCE_IR_FILE=str(folder / "ir.bin"))

    def set_ir(self, value):
        self.ir_signal[0:1] = {"clear": b"C", "near": b"N", "missing": b"M"}[value]

    def probe(self):
        config = settings(self.folder, self.devices, self.library, False)
        result = subprocess.check_output(
            [sys.executable, "-m", __spec__.name, "--virtual-adc", "--probe", "--config", str(config)],
            env=self.env, timeout=8,
        )
        report = json.loads(result)
        require(report["communications_ok"], report)
        require(all(check["status"] == "ok" for check in report["checks"].values()), report)
        require(not self.devices.steering_writes and not set(self.devices.rear_packets) & {34, 37},
                "probe issued a drive write")
        require(self.devices.lidar_packets == [b"\xa5\x50"], "probe started a LiDAR scan")
        print("PASS probe: rear, steering, lidar and IR", flush=True)

    @contextmanager
    def service(self, commissioned=True):
        config = settings(self.folder, self.devices, self.library, commissioned)
        log_root = self.folder / ("driving" if commissioned else "calibration")
        existing = set(log_root.iterdir()) if log_root.exists() else set()
        args = [sys.executable, "-m", __spec__.name, "--virtual-adc", "--hardware", "--config", str(config),
                "--port", "0", "--data-dir", str(log_root)]
        with subprocess.Popen(args, env=self.env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True) as proc:
            try:
                proc.stdout.readline()
                line = proc.stdout.readline().strip()
                require("PowerOn hardware listening" in line, f"Pi startup failed: {line}")
                port = int(line.rsplit(":", 1)[1])
                run, = set(log_root.iterdir()) - existing
                yield proc, VehicleClient(port, self.token), run
            except Exception:
                for run in set(log_root.iterdir()) - existing:
                    events = run / "events.jsonl"
                    if events.is_file():
                        recent = [json.loads(line) for line in events.read_text(encoding="utf-8").splitlines()]
                        print([row for row in recent if row["type"] in ("pi_claim", "pi_stop", "autonomy_end")][-8:],
                              file=sys.stderr)
                raise
            finally:
                if proc.poll() is None:
                    proc.terminate()
                try:
                    _, stderr = proc.communicate(timeout=6)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.communicate()
                    raise
                require(proc.returncode == 0, stderr)
        require(not self.devices.errors, self.devices.errors)

    def safe_output(self):
        return self.devices.rear_output == (0, 0) and self.devices.registers[64] == 0

    def calibrate(self):
        with self.service(False) as (_, client, _):
            reject(lambda: client.request("/claim", {"mode": "manual"}), "commissioning")
            wait_for(lambda: client.status()["sample"])
            prompts = iter((2000, 2227, 1773))

            def place_steering(_):
                tick = next(prompts)
                self.devices.registers[132] = tick
                wait_for(lambda: client.status()["sample"][2] == tick)

            out = io.StringIO()
            with redirect_stdout(out), patch("builtins.input", side_effect=place_steering):
                measure_steering(client)
            require("center_tick = 2000\nleft_tick = 2227\nright_tick = 1773" in out.getvalue(), out.getvalue())
            self.devices.registers[132] = 2000
            positions = iter(((0, 0), (1200, -1200)))

            def push(_):
                left, right = next(positions)
                self.devices.positions = (left, right)
                wait_for(lambda: client.status()["sample"][1] == [left % 2**32, right % 2**32])

            out = io.StringIO()
            with redirect_stdout(out), patch("builtins.input", side_effect=push):
                measure_rear(client, 0.60)
            require("left_m_per_count = 0.0005\nright_m_per_count = -0.0005" in out.getvalue(), out.getvalue())
            require(self.safe_output(), "calibration energized the vehicle")
            print("PASS locked calibration: steering limits and signed left/right wheel scales", flush=True)

    def manual(self, client):
        port = client.base.rsplit(":", 1)[1].partition("/")[0]
        reject(VehicleClient(int(port), "x" * 48).status, "credential")
        with client.lease("manual") as lease:
            reject(lambda: client.request("/claim", {"mode": "manual"}), "owns vehicle")
            reject(lambda: lease.drive(.08, 45), "invalid command")
            lease.drive(.08, 10)
            wait_for(lambda: self.devices.rear_output == (145, -175) and self.devices.registers[132] == 2114)
            require(self.devices.registers[98] == 25, "steering watchdog not configured")
            wait_for(self.safe_output)
            require(client.status()["stop_reason"] == "operator lease expired", client.status())
        with client.lease("manual") as lease:
            lease.drive(-.07, 0)
            wait_for(lambda: self.devices.rear_output == (-140, 140))
            client.stop()
            wait_for(self.safe_output)
        start_index = len(self.devices.rear_writes)
        result = subprocess.check_output([sys.executable, "-m", "vehicle", "--port", port,
                                          "pulse", "--speed", "0.06", "--seconds", "0.20"],
                                         env=self.env, timeout=5)
        require((37, (120, -120)) in self.devices.rear_writes[start_index:], "PC pulse never reached the driver")
        require(json.loads(result)["output_qpps"] == [0, 0] and self.safe_output(), result)
        print("PASS manual: auth, exclusive lease, steering limit, forward/reverse, stop and operator timeout", flush=True)

    def heartbeat_until(self, lease, condition, timeout=4):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if condition():
                return
            try:
                lease.heartbeat()
            except RuntimeError as error:
                if condition():
                    return
                raise AssertionError(f"{error}; vehicle status: {lease.client.status()}") from error
            time.sleep(.06)
        raise AssertionError(f"timeout; vehicle status: {lease.client.status()}")

    def forward(self):
        left, right = self.devices.rear_output
        return left > 0 > right

    def lidar(self, client):
        for problem in ("missing", "blind"):
            self.devices.lidar_mode = "clear"
            with client.lease("lidar") as lease:
                self.heartbeat_until(lease, self.forward)
                self.devices.lidar_mode = problem
                self.heartbeat_until(lease, lambda: self.devices.rear_output == (0, 0))
                if problem == "missing":
                    self.heartbeat_until(lease, self.safe_output)
                    require(client.status()["stop_reason"] != "operator lease expired", client.status())
                else:
                    client.stop()
                wait_for(self.safe_output, 3)
            self.devices.lidar_mode = "clear"
            time.sleep(.18)
            require(self.safe_output(), "LiDAR motion resumed without a new operator request")
        print("PASS LiDAR: USB scan, corridor drive, lost scans and front coverage", flush=True)

    def ir(self, client):
        self.set_ir("missing")
        wait_for(lambda: client.status()["ir_error"])
        with client.lease("ir") as lease:
            for _ in range(2):
                try:
                    lease.heartbeat()
                except RuntimeError as error:
                    raise AssertionError(client.status()) from error
                time.sleep(.05)
                require(self.devices.rear_output == (0, 0), "IR drove before a fresh sample")
            self.set_ir("clear")
            self.heartbeat_until(lease, self.forward)
            client.stop()
            wait_for(self.safe_output)
        for problem, reason in (("near", "front_too_close"), ("missing", "sampling unavailable")):
            self.set_ir("clear")
            wait_for(lambda: (state if (state := client.status())["ir_sample"] and
                              (state["ir_sample"][2][1] or 0) > 600 else None))
            with client.lease("ir") as lease:
                self.heartbeat_until(lease, self.forward)
                self.set_ir(problem)
                wait_for(self.safe_output)
                require(reason in client.status()["stop_reason"], client.status())
            self.set_ir("clear")
            time.sleep(.14)
            require(self.safe_output(), "IR motion resumed without a new operator request")
        print("PASS IR: startup wait, ADS1115 reads, native wall follow, obstacle and I²C interruption", flush=True)

    def fault_and_shutdown(self, client, process):
        with client.lease("manual") as lease:
            lease.drive(.06, 0)
            wait_for(self.forward)
            process.terminate()
            wait_for(self.safe_output)
        for device, error_text in (("steering_missing", "Dynamixel"), ("rear_counts_missing", "78")):
            with self.service() as (_, client, _):
                with client.lease("manual") as lease:
                    lease.drive(.06, 0)
                    wait_for(self.forward)
                    setattr(self.devices, device, True)
                    fault = wait_for(lambda: client.status()["fault"])
                    require(error_text in fault and self.safe_output(), fault)
                    previous = len(self.devices.rear_packets)
                    time.sleep(.12)
                    require(len(self.devices.rear_packets) == previous, "fault kept feeding the rear bus")
                    reject(lambda: client.request("/claim", {"mode": "manual"}), "latched")
            setattr(self.devices, device, False)
        print("PASS shutdown and latched rear/steering communication faults", flush=True)

    def recording(self, folder):
        report = json.loads(subprocess.check_output(
            [sys.executable, "-m", "vehicle.drive_data", "analyze", str(folder), "--csv", str(self.folder / "run.csv")],
            timeout=8,
        ))
        require(report["run_state"] == "closed" and report["scan_count"] > 0, report)
        require(report["travel_during_observed_intervals_m"] > 0, report)
        require(any(event["acknowledged"] for event in report["driver_stop_events"]), report)
        require("measured_steer_tick" in (self.folder / "run.csv").read_text(encoding="utf-8").splitlines()[0],
                "CSV missing measured steering")
        records = [json.loads(line) for line in (folder / "events.jsonl").read_text(encoding="utf-8").splitlines()]
        require(any(row["type"] == "ir_plan" for row in records), "IR decisions missing from recording")
        print("PASS recorded telemetry, LiDAR scans, IR decisions and analyzed CSV", flush=True)


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "--virtual-adc":
        return service_with_virtual_adc()
    if pty is None:
        raise SystemExit("The virtual acceptance test requires macOS or Linux pseudo-terminals")
    with TemporaryDirectory(prefix="poweron-acceptance-") as scratch, VirtualDevices() as devices:
        folder = Path(scratch)
        library = folder / "poweron-ir.so"
        source = Path(__file__).resolve().parents[1] / "ir_bridge.cpp"
        subprocess.run(["c++", "-std=c++11", "-O2", "-shared", "-fPIC", str(source), "-o", str(library)], check=True)
        signal = folder / "ir.bin"
        signal.write_bytes(b"C")
        with signal.open("r+b") as stream, mmap.mmap(stream.fileno(), 1) as ir_signal:
            test = Acceptance(folder, devices, library, ir_signal)
            test.probe()
            test.calibrate()
            with test.service() as (process, client, run):
                test.manual(client)
                test.lidar(client)
                test.ir(client)
                test.fault_and_shutdown(client, process)
            test.recording(run)


if __name__ == "__main__":
    raise SystemExit(main())
