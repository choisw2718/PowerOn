from contextlib import redirect_stdout
from io import StringIO
import json
from pathlib import Path
import tempfile
from unittest import TestCase
from unittest.mock import Mock, patch

from hardware.generate_firmware_profile import HEADER, render_header
from vehicle import __main__ as control
from vehicle.manual_control import calibration


class EncoderCalibrationTest(TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.path = self.root / "hardware/control_profile.json"
        self.path.parent.mkdir()
        self.source = (calibration.ROOT / "hardware/control_profile.json").read_bytes()
        self.path.write_bytes(self.source)
        self.header = self.root / HEADER.relative_to(calibration.ROOT)
        self.header.parent.mkdir(parents=True)
        self.header.write_text(render_header(), encoding="utf-8")
        self.original = json.loads(self.source)
        self.inputs = dict(straight_distance_m=0.75, left_straight_counts=750, right_straight_counts=-1500)

    def apply(self):
        calibration.apply_straight_inputs(self.inputs, self.original, self.root)

    def test_apply_updates_only_three_values_and_generates_matching_header(self):
        self.apply()
        self.apply()  # Repeating the same save is harmless.
        result = json.loads(self.path.read_bytes())
        expected = json.loads(self.source)
        for key, value in self.inputs.items():
            expected["dual_rear"][key]["value"] = value
        self.assertEqual(result, expected)
        params = {k: {name: entry["value"] for name, entry in v.items()} for k, v in result.items()}
        self.assertEqual(self.header.read_text(encoding="utf-8"), render_header(params))
        self.assertIn("kRightSignedMPerCount = -0.0005f", render_header(params))
        # A different measurement since capture wins.
        other = dict(self.inputs, straight_distance_m=0.8, right_straight_counts=-1400)
        with self.assertRaises(ValueError):
            calibration.apply_straight_inputs(other, self.original, self.root)
        self.assertEqual(json.loads(self.path.read_bytes()), expected)

    def test_header_write_failure_restores_profile(self):
        real_write = calibration.atomic_write
        def fail_header(path, data):
            if path == self.header:
                raise PermissionError("open header")
            real_write(path, data)
        with patch.object(calibration, "atomic_write", side_effect=fail_header), self.assertRaises(PermissionError):
            self.apply()
        self.assertEqual(self.path.read_bytes(), self.source)

    def test_guided_entry_point_uses_same_run_and_waits_for_save_choice(self):
        for choice in ("", "y"):
            with self.subTest(choice=choice):
                push = {"dual_rear_inputs": self.inputs, "signed_m_per_raw_count": (0.001, -0.0005)}
                nano = Mock()
                with (patch("sys.argv", ["vehicle", "--calibrate-encoders", "--host", "fake",
                                         "--data-dir", str(self.root / "runs")]),
                      patch("sys.stdin.isatty", return_value=True),
                      patch("builtins.input", side_effect=["", "0.75", choice]),
                      patch.object(calibration, "WifiController", return_value=nano),
                      patch.object(calibration, "capture_push") as capture,
                      patch.object(calibration, "analyze_run", return_value=({"straight_push": push}, [])) as analyze,
                      patch.object(calibration, "apply_straight_inputs") as save, redirect_stdout(StringIO())):
                    self.assertEqual(control.main(), 0)
                capture.assert_called_once_with(nano, 20)
                nano.close_safely.assert_called_once_with(send_idle=False)
                folder = analyze.call_args.args[0]
                analyze.assert_called_once_with(folder, straight_distance_m=0.75)
                manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
                self.assertEqual((manifest["state"], manifest["mode"]), ("closed", "encoder-calibration"))
                self.assertEqual(manifest["straight_distance_m"], 0.75)
                if choice:
                    save.assert_called_once_with(self.inputs, manifest["hardware_profile"])
                else:
                    save.assert_not_called()

    def test_capture_queries_only_stopped_dual_firmware(self):
        status = "STATUS mode=dual_rear ready=0 armed=0 enabled=0 telemetry=1"
        with (patch.object(calibration, "RearSession") as session, patch.object(calibration, "KeyboardInput") as keys,
              redirect_stdout(StringIO())):
            rear = session.return_value
            rear.receive.return_value = status
            keys.return_value.__enter__.return_value.read.side_effect = [None, "\r"]
            calibration.capture_push(Mock(), 20)
            self.assertEqual(rear.poll_telemetry.call_count, 2)
            rear.select_steering.assert_not_called()
            rear.send.assert_not_called()
            for invalid in ("STATUS mode=encoder_bench", status.replace("armed=0", "armed=1")):
                rear.receive.return_value = invalid
                with self.assertRaises(ValueError):
                    calibration.capture_push(Mock(), 20)
