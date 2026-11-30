import contextlib
import csv
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from lidar.autopilot.runner import main
from simulation.track.simulator import SCENARIOS, ray_scan, wall_segments


class DriveReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        scenario = SCENARIOS["straight"]
        cls.samples = list(ray_scan(wall_segments(scenario.outlines), 0, scenario.start_y))

    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.folder = Path(directory.name)

    def write_csv(self, rotations=5):
        capture = self.folder / "scan.csv"
        with capture.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(("host_receive_elapsed_s", "start_of_rotation", "angle_deg", "distance_mm", "quality"))
            for rotation in range(rotations):
                writer.writerows((rotation * 0.16, int(index == 0), *point)
                                 for index, point in enumerate(self.samples))
            writer.writerow((rotations * 0.16, 1, *self.samples[0]))
        return capture

    def write_session(self, end_times, *, rejected=(), receive_delay=0):
        origin = 200.0
        (self.folder / "manifest.json").write_text(json.dumps({"start_monotonic_s": origin}), encoding="utf-8")
        with (self.folder / "scans.jsonl").open("w", encoding="utf-8") as stream:
            for index, end in enumerate(end_times):
                json.dump({"type": "scan", "t_s": end + receive_delay,
                           "start": origin + end - 0.16, "end": origin + end,
                           "usable": index not in rejected, "samples": self.samples}, stream)
                stream.write("\n")

    def replay(self, *args, dual_rear=True):
        stdout, stderr = io.StringIO(), io.StringIO()
        with (patch("sys.argv", ["lidar.autopilot", "--replay-drive", "--provisional", *args]),
              patch.dict("lidar.autopilot.replay.PARAMETERS",
                         {"dual_rear": {"selected": dual_rear, "max_wheel_speed_mps": 0}}),
              patch("lidar.autopilot.runner.WifiController", side_effect=AssertionError("Network used in replay")),
              contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr)):
            result = main()
        self.assertEqual(result, 0, stderr.getvalue())
        return json.loads(stdout.getvalue())

    def test_csv_arms_after_three_scans_and_emits_the_dual_speed_protocol(self):
        args = ("--csv", str(self.write_csv()), "--scan-timing")
        report = self.replay(*args)
        self.assertEqual(report, self.replay(*args))
        self.assertEqual(report["end_reason"], "end of capture")
        self.assertEqual(report["summary"]["gate_actions"], {"observe": 2, "drive": 3})
        self.assertGreater(report["timeline"][0]["ray_span_ms"], 0)
        commands = [event for event in report["timeline"] if event["type"] == "command"]
        self.assertEqual([event["action"] for event in commands], ["arm", "drive", "drive", "drive", "stop"])
        self.assertEqual(commands[0]["t_s"], 0.48)
        for event in commands[1:4]:
            self.assertTrue(event["command"].startswith("LIDAR SPEED "))
            self.assertGreater(float(event["command"].split()[2]), 0)
            self.assertLessEqual(float(event["command"].split()[2]), 0.15)
            self.assertLessEqual(event["lease_ms"], 500)

    def test_single_rear_uses_the_pwm_protocol(self):
        report = self.replay("--csv", str(self.write_csv()), dual_rear=False)
        self.assertEqual(report["settings"]["rear_drive"], "single_rear")
        self.assertTrue(all(event["command"].startswith("LIDAR DRIVE ") for event in report["timeline"]
                            if event.get("action") == "drive" and event["type"] == "command"))
        self.assertEqual(report["summary"]["commands"]["drive"], 3)

    def test_added_delay_stops_before_arming(self):
        report = self.replay("--csv", str(self.write_csv()), "--replay-delay-ms", "160")
        self.assertEqual(report["end_reason"], "Stopped: lidar plan expired")
        self.assertEqual(report["summary"]["commands"], {})
        self.assertEqual(report["summary"]["gate_actions"], {"stale": 1})

    def test_session_uses_receive_time_and_filters_rejected_scans(self):
        self.write_session([0.16, 0.32, 0.48, 0.64, 0.80, 0.96], rejected=(1,), receive_delay=0.025)
        report = self.replay("--session", str(self.folder))
        self.assertEqual(report["summary"]["unusable_scans"], 1)
        self.assertEqual(report["summary"]["scan_gaps"], 1)
        self.assertEqual(report["timeline"][0]["age_ms"], 25)
        arm = next(event for event in report["timeline"] if event.get("action") == "arm")
        self.assertEqual(arm["t_s"], 0.825)

    def test_short_gap_coasts_then_resumes_only_after_fresh_plans(self):
        self.write_session([0.16, 0.32, 0.48, 0.64, 0.96, 1.12, 1.28])
        report = self.replay("--session", str(self.folder))
        self.assertEqual(report["summary"]["scan_gaps"], 1)
        self.assertEqual(report["summary"]["lease_expirations"], 0)
        after_gap = [(event["t_s"], event["action"]) for event in report["timeline"]
                     if event["type"] == "command" and 0.8 < event["t_s"] < 1.2]
        self.assertEqual(after_gap, [(0.84, "coast"), (0.96, "coast"), (1.12, "drive")])

    def test_long_gap_expires_lease_and_rejects_a_renewal(self):
        self.write_session([0.16, 0.32, 0.48, 1.4, 1.56])
        report = self.replay("--session", str(self.folder))
        self.assertEqual(report["summary"]["lease_expirations"], 1)
        self.assertEqual(report["summary"]["commands"], {"arm": 1, "drive": 1, "coast": 1, "rejected": 1})
        self.assertIn("command window expired", report["end_reason"])

    def test_duration_limit_leaves_time_for_no_full_lease(self):
        report = self.replay("--csv", str(self.write_csv()), "--seconds", "0.60")
        self.assertEqual(report["end_reason"], "duration limit")
        self.assertEqual(report["summary"]["commands"], {})
