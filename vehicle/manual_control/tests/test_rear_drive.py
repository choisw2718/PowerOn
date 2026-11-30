from contextlib import redirect_stdout
from importlib.util import find_spec
from io import StringIO
from types import SimpleNamespace
import threading
import unittest
from unittest.mock import Mock, patch

from vehicle import __main__ as control
from vehicle.manual_control import rear_drive
from vehicle.wifi.client import READY_BANNER, WifiController


class FakeNano:
    def __init__(self, ready=True):
        self.commands = []
        self.stop_event = threading.Event()
        self.closed = False
        self.socket = self
        report = (
            f"STATUS mode=dual_rear ready={int(ready)} max_mps=0.100 fault=none\r\n"
            "REAR left count=-4 invalid=0\r\n"
            "REAR right count=8 invalid=1\r\n"
            "STEERING steer_center=0.000deg\r\n"
        ).encode("ascii")
        self.status_report = report
        self.initial_data = READY_BANNER + b"\r\n" + report + report[:12]
        self.replies = bytearray(report[12:])
        self.speed_reply = b"OK SPEED\r\n"

    def send(self, command):
        self.commands.append(command)
        if command.startswith("SPEED "):
            self.replies.extend(self.speed_reply)
        elif command.startswith("STEER "):
            self.replies.extend(b"OK\r\n")
        elif command == "STATUS":
            self.replies.extend(self.status_report)
        elif command.startswith("DUAL TEST "):
            self.replies.extend(b"OK DUAL TEST\r\n")
        else:
            self.replies.extend(f"OK {command}\r\n".encode("ascii"))

    def recv(self, size):
        if not self.replies:
            raise AssertionError("Unexpected read with no queued response")
        chunk = bytes(self.replies[:size])
        del self.replies[:size]
        return chunk

    def try_send_optional(self, command):
        self.send(command)
        return True

    def close_safely(self):
        self.closed = True
        return True


class EncoderUsbPortTests(unittest.TestCase):
    @unittest.skipUnless(find_spec("serial"), "pyserial is required for the USB test")
    def test_port_open_failure_retries_with_the_current_port(self):
        first = SimpleNamespace(device="COM6", vid=0x2341, pid=0x8057)
        second = SimpleNamespace(device="COM12", vid=0x2341, pid=0x8057)
        with (
            patch.object(rear_drive, "_monitor_usb_port", side_effect=[OSError("Access denied"), KeyboardInterrupt]) as open_port,
            patch("serial.tools.list_ports.comports", side_effect=[[first], [second]]),
            patch("sys.stdin.isatty", return_value=True),
            patch("builtins.input", return_value="") as prompt,
            redirect_stdout(StringIO()) as output,
        ):
            self.assertEqual(rear_drive.run_usb_encoder_test(""), 0)

        self.assertEqual([call.args[0] for call in open_port.call_args_list], ["COM6", "COM12"])
        prompt.assert_called_once()
        self.assertIn("Access denied", output.getvalue())

    def test_usb_query_waits_for_encoder_reply(self):
        connection = Mock()
        connection.readline.side_effect = [b"READY USB\r\n", b"ENCODERS -4", b" 0 8 1\r\n"]
        self.assertEqual(rear_drive._read_usb_encoders(connection), "ENCODERS -4 0 8 1")
        connection.write.assert_called_once_with(b"?")

    def test_stalled_usb_open_terminates_only_the_worker(self):
        worker = Mock()
        worker.poll.return_value = None
        replies = Mock()
        replies.get.side_effect = rear_drive.queue.Empty
        with (
            patch.object(rear_drive.subprocess, "Popen", return_value=worker),
            patch.object(rear_drive.queue, "Queue", return_value=replies),
            patch.object(rear_drive.threading, "Thread"),
        ):
            with self.assertRaisesRegex(TimeoutError, "Opening or configuring the USB port stalled"):
                rear_drive._monitor_usb_port("COM6")
        worker.terminate.assert_called_once_with()
        worker.wait.assert_called_once_with(timeout=0.5)

    def test_rescan_finds_sketch_on_a_new_port_after_bootloader(self):
        bootloader = SimpleNamespace(device="COM8", vid=0x2341, pid=0x0057)
        nano = SimpleNamespace(device="COM12", vid=0x2341, pid=0x8057)
        comports = Mock(side_effect=[[bootloader], [nano]])

        with patch("sys.stdin.isatty", return_value=True), patch("builtins.input", return_value="") as prompt, \
                redirect_stdout(StringIO()) as output:
            self.assertEqual(rear_drive._select_encoder_usb_port(comports), "COM12")

        prompt.assert_called_once()
        self.assertEqual(comports.call_count, 2)
        self.assertIn("COM8 - Nano 33 IoT bootloader", output.getvalue())
        self.assertNotIn("1. COM8", output.getvalue())

    def test_multiple_nanos_can_be_selected_from_the_port_list(self):
        nano_a = SimpleNamespace(device="COM12", vid=0x2341, pid=0x8057, description="Nano A")
        nano_b = SimpleNamespace(device="COM15", vid=0x2341, pid=0x8057, description="Nano B")
        comports = Mock(return_value=[nano_b, nano_a])

        with patch("sys.stdin.isatty", return_value=True), patch("builtins.input", return_value="2"), \
                redirect_stdout(StringIO()) as output:
            self.assertEqual(rear_drive._select_encoder_usb_port(comports), "COM15")

        self.assertIn("1. COM12 - Nano A", output.getvalue())
        self.assertIn("2. COM15 - Nano B", output.getvalue())

    def test_no_ports_can_quit_without_selecting_a_port(self):
        with patch("sys.stdin.isatty", return_value=True), patch("builtins.input", return_value="Q"), \
                redirect_stdout(StringIO()) as output:
            self.assertIsNone(rear_drive._select_encoder_usb_port(Mock(return_value=[])))

        self.assertIn("No Nano 33 IoT in sketch mode found.", output.getvalue())


class RearDriveTests(unittest.TestCase):
    def test_backpressure_skips_optional_request_and_restores_control_timeout(self):
        controller = WifiController.__new__(WifiController)
        controller.write_lock = threading.Lock()
        controller.socket = Mock()
        controller.socket.gettimeout.return_value = 0.2
        controller.socket.send.side_effect = BlockingIOError()
        self.assertFalse(controller.try_send_optional("TELEMETRY"))
        controller.socket.setblocking.assert_called_once_with(False)
        controller.socket.settimeout.assert_called_once_with(0.2)

    def test_telemetry_poll_does_not_wait_for_or_consume_control_ack(self):
        nano = FakeNano()
        nano.initial_data = b""
        nano.replies.clear()
        session = rear_drive.RearSession(nano)
        session.enable_telemetry("STATUS telemetry=1", 20)
        with patch.object(rear_drive.select, "select",
                          side_effect=lambda readers, writers, *_: ([], writers, [])):
            session.poll_telemetry()
            session.poll_telemetry()
        self.assertEqual(nano.commands, ["TELEMETRY"])
        nano.replies[:] = b"TELEMETRY sample_us=100000\r\nOK SPEED\r\n"
        self.assertEqual(session.receive("OK SPEED"), "OK SPEED")
        self.assertIsNone(session.telemetry_sent)

    def run_keys(self, nano, keys):
        now = 0.0
        events = iter(keys)

        class FakeKeyboard:
            def __enter__(self):
                return self

            def __exit__(self, *_):
                pass

            def read(self, timeout):
                nonlocal now
                now, key = next(events)
                return key

        args = SimpleNamespace(port=5000, connect_timeout=1, ready_timeout=1, sensors=False, steering="dynamixel")
        with patch.object(control, "WifiController", return_value=nano), \
                patch.object(rear_drive, "KeyboardInput", FakeKeyboard), \
                patch.object(rear_drive.time, "monotonic", lambda: now), \
                redirect_stdout(StringIO()):
            result = control.connected_run(args, "fake-nano", False, None)
        self.assertTrue(nano.closed)
        return result

    def test_keyboard_renews_steers_stops_through_zero_and_expires(self):
        nano = FakeNano()
        keys = [(0.1, "a"), (0.2, "w"), (0.31, None), (0.4, "a"), (0.5, "s"),
                (1.1, "s"), (1.22, None), (2.11, None), (2.2, "q")]
        self.assertEqual(self.run_keys(nano, keys), 0)
        self.assertEqual(nano.commands, [
            "STEERING dynamixel", "STEER 2.0", "DUAL ARM", "SPEED 0.020 2.0", "SPEED 0.020 2.0",
            "SPEED 0.020 4.0", "STOP", "DUAL ARM", "SPEED -0.020 4.0",
            "SPEED -0.020 4.0", "STOP",
        ])

    def test_uncalibrated_keyboard_only_steers(self):
        # Rear wheel calibration is independent of the steering handshake.
        nano = FakeNano(ready=False)
        self.assertEqual(self.run_keys(nano, [(0.1, "w"), (0.2, "a"), (0.3, "q")]), 0)
        self.assertEqual(nano.commands, ["STEERING dynamixel", "STEER 2.0"])

    def test_unconfigured_beam_blocks_keyboard_before_arm(self):
        nano = FakeNano()
        original = nano.send
        def reply(command):
            if command == "STEERING dynamixel":
                nano.commands.append(command)
                nano.replies.extend(b"ERR STEERING uncalibrated present_tick=1950\r\n")
            else:
                original(command)
        nano.send = reply
        self.assertEqual(self.run_keys(nano, []), 1)
        self.assertEqual(nano.commands, ["STEERING dynamixel"])

    def test_speed_fault_exits_instead_of_renewing(self):
        nano = FakeNano()
        nano.speed_reply = b"ERR SPEED requires DUAL ARM fault=left_encoder_motion\r\n"
        self.assertEqual(self.run_keys(nano, [(0.1, "w")]), 1)
        self.assertEqual(nano.commands, ["STEERING dynamixel", "DUAL ARM", "SPEED 0.020 0.0"])

    def test_encoder_monitor_reads_both_wheels_without_sending_drive_commands(self):
        nano = FakeNano(ready=False)
        output = StringIO()
        with patch.object(rear_drive.time, "sleep", side_effect=[None, KeyboardInterrupt]), redirect_stdout(output):
            with self.assertRaises(KeyboardInterrupt):
                rear_drive.run_rear_drive(nano, SimpleNamespace(encoder_test=True))
        self.assertRegex(output.getvalue(), r"LEFT count=\s*-4  invalid=0")
        self.assertRegex(output.getvalue(), r"RIGHT count=\s*8  invalid=1")
        self.assertEqual(output.getvalue().count("LEFT count="), 2)
        self.assertEqual(nano.commands, ["STATUS"])

    def test_bench_pulse_only_commands_the_selected_wheel(self):
        nano = FakeNano(ready=False)
        args = SimpleNamespace(encoder_test=False, rear_status=False, steering="servo", rear_test=("R", "-5"))
        with patch.object(rear_drive.time, "sleep"), redirect_stdout(StringIO()) as output:
            rear_drive.run_rear_drive(nano, args)
        self.assertEqual(nano.commands, ["STEERING servo", "DUAL TEST R -5.000", "STATUS"])
        self.assertIn("REAR right count=8 invalid=1", output.getvalue())
