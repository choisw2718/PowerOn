import csv
import json
from pathlib import Path
import tempfile
import unittest

from vehicle.drive_data.analysis import analyze_run, write_samples


class DriveAnalysisTests(unittest.TestCase):
    def build_run(self, *, scale="1000000,-1000000", interrupted=False, lidar=False):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        run = Path(directory.name)
        (run / "manifest.json").write_text(json.dumps({"run_id": "fixture", "state": "closed"}))
        events = []

        def add(t, **fields):
            events.append(dict(t_s=round(t, 6), connection="nano", **fields))

        add(0, type="nano_reply", line=("STATUS telemetry=1 rear_track_mm=150 profile_bus_mv=8000"
                                       f" encoder_nm_per_count={scale}"))
        add(0.2, type="operator_mark", number=1)
        if lidar:
            add(0.606, type="lidar_stop", confirmed=True, reason="USB disconnected")
        for i in range(31):
            t = i / 20
            if interrupted and i == 14:
                continue
            armed = int(i < 12)
            counts = 25 * min(i, 11) + sum((20, 12, 6, 2)[:max(0, i - 11)])
            # Both clocks and the raw signed left/right counters wrap within the run.
            clock_base = 0xffffffff - 239999
            clock = (clock_base + 50000 * i) & 0xffffffff
            # On the first post-cut reply the last encoder sample still precedes the cut.
            cut_clock = (clock_base + 606000) & 0xffffffff if not armed else 0
            inline = lidar and armed
            command = "LIDAR SPEED 0.500 0.00 500 T" if inline else "TELEMETRY"
            prefix = "OK LIDAR SPEED LEASE" if inline else "TELEMETRY"
            add(t + 0.005, type="nano_command", command=command)
            add(t + 0.015, type="nano_reply", line=(
                f"{prefix} sample_us={clock} reply_us={(clock + 10000) & 0xffffffff} "
                f"cut={1 - armed} cut_us={cut_clock} count={self.signed(2147483600 + counts)},"
                f"{self.signed(-2147483600 - counts)} invalid=0,0 speed_mmps=500,500 target_mmps=500,500 "
                f"pwm={100 * armed},{-100 * armed} request_mmps={500 * armed} ramp_mmps={500 * armed} "
                "steer_mdeg=0,0 wheel_mdeg=0,0 servo_us=1597,1416 steering=servo "
                f"steer_ready=1 steer_limited=0 armed={armed} bench=0 fault=none"
            ))
        events.sort(key=lambda item: item["t_s"])
        (run / "events.jsonl").write_text("".join(json.dumps(event) + "\n" for event in events))
        return run

    @staticmethod
    def signed(count):
        return (count + 2**31) % 2**32 - 2**31

    def test_measures_wrapped_counts_rollout_coast_and_exports_csv(self):
        run = self.build_run()
        report, rows = analyze_run(run)
        self.assertEqual(report["telemetry_samples"], 31)
        self.assertEqual(report["operator_marks"], [{"number": 1, "t_s": 0.2}])
        self.assertAlmostEqual(report["median_poll_round_trip_ms"], 10)
        self.assertAlmostEqual(report["peak_forward_encoder_mps"], 0.5)
        self.assertAlmostEqual(report["travel_during_observed_intervals_m"], 0.315)
        self.assertEqual(len(report["stops"]), 1)
        self.assertAlmostEqual(report["stops"][0]["travel_after_cut_m"], 0.01856)
        self.assertAlmostEqual(report["stops"][0]["time_to_last_count_s"], 0.144)
        output = run / "telemetry.csv"
        write_samples(output, rows)
        with output.open(newline="") as stream:
            exported = list(csv.DictReader(stream))
        self.assertEqual(len(exported), len(rows))
        self.assertEqual(exported[0]["d5_goal_us"], "1597")

    def test_lidar_ack_and_post_stop_polls_share_the_board_clock(self):
        run = self.build_run(lidar=True)
        report, rows = analyze_run(run)
        self.assertEqual(report["telemetry_samples_by_source"], {"lidar_ack": 12, "poll": 19})
        self.assertEqual(report["lidar_stop_commands"], [
            {"t_s": 0.606, "confirmed": True, "reason": "USB disconnected"},
        ])
        self.assertAlmostEqual(report["median_lidar_command_round_trip_ms"], 10)
        self.assertAlmostEqual(report["median_poll_round_trip_ms"], 10)
        self.assertEqual(rows[11]["segment"], rows[12]["segment"])
        self.assertAlmostEqual(report["peak_forward_encoder_mps"], 0.5)
        self.assertEqual(report["wheel_tracking_rms_mps"], {"left": 0.0, "right": 0.0})
        self.assertAlmostEqual(report["stops"][0]["travel_after_cut_m"], 0.01856)

    def test_reference_recovers_signed_scale_before_any_profile_calibration(self):
        run = self.build_run(scale="0,0")
        reference = run / "reference.csv"
        reference.write_text("t_s,distance_m\n" + "".join(
            f"{i / 30},{0.6 * i / 30}\n" for i in range(13)
        ))
        report, _ = analyze_run(run, reference, reference_offset_s=0.05)
        self.assertIsNone(report["peak_forward_encoder_mps"])
        self.assertEqual(report["quality"]["rows_without_encoder_scale"], 31)
        self.assertAlmostEqual(report["reference"]["peak_abs_speed_mps"], 0.6)
        left, right = report["reference"]["signed_m_per_raw_count_candidate"]
        self.assertAlmostEqual(left, 0.0012)
        self.assertAlmostEqual(right, -0.0012)

    def test_unpowered_push_from_raw_wrapped_counts(self):
        run = self.build_run(scale="0,0")
        event_file = run / "events.jsonl"
        events = [json.loads(line) for line in event_file.read_text().splitlines()]
        samples = [event for event in events if event.get("line", "").startswith("TELEMETRY ")]
        for i, event in enumerate(samples):
            n = max(0, min(i - 8, 12)) * 50
            fields = event["line"].split()
            fields = ["armed=0" if item.startswith("armed=") else item for item in fields]
            fields = [f"count={self.signed(2147483610 + n)},{-2*n}" if item.startswith("count=")
                      else item for item in fields]
            event["line"] = " ".join(fields)
        event_file.write_text("\n".join(map(json.dumps, events)))
        report, _ = analyze_run(run, straight_distance_m=0.6)
        push = report["straight_push"]
        self.assertEqual(push["dual_rear_inputs"], dict(straight_distance_m=0.6, left_straight_counts=600,
                                                        right_straight_counts=-1200))
        self.assertEqual(push["signed_m_per_raw_count"], (0.001, -0.0005))
        (run / "manifest.json").write_text(json.dumps(dict(mode="encoder-calibration", state="closed",
                                                           straight_distance_m=0.6)))
        self.assertEqual(analyze_run(run)[0]["straight_push"], push)
        original = samples[13]["line"]
        for bad in (original.replace("armed=0", "armed=1"), original.replace("invalid=0,0", "invalid=1,0"),
                    original.replace(",-500 ", ",20 ")):
            samples[13]["line"] = bad
            event_file.write_text("\n".join(map(json.dumps, events)))
            with self.assertRaises(ValueError):
                analyze_run(run, straight_distance_m=0.6)

    def test_crossing_a_gap_cannot_produce_stop_distance(self):
        run = self.build_run()
        log = run / "events.jsonl"
        lines = [entry for entry in map(json.loads, log.read_text().splitlines())
                 if not 0.65 <= entry["t_s"] <= 1.0]
        log.write_text("".join(json.dumps(entry) + "\n" for entry in lines))
        report, _ = analyze_run(run)
        self.assertEqual(report["stops"], [])
        self.assertEqual(report["quality"]["sample_gaps"], 1)
        self.assertEqual(report["quality"]["incomplete_stop_windows"], 1)

    def test_existing_log_still_reports_legacy_speed_ack(self):
        run = self.build_run()
        (run / "events.jsonl").write_text(json.dumps(dict(
            type="nano_reply", t_s=1, line="OK SPEED speed_mmps=200,400"
        )) + "\n")
        report, rows = analyze_run(run)
        self.assertEqual(rows, [])
        self.assertAlmostEqual(report["peak_firmware_reported_abs_mps"], 0.3)
        self.assertIsNone(report["peak_forward_encoder_mps"])
