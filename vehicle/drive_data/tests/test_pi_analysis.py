import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from vehicle.drive_data.analysis import analyze_run, write_samples


class PiAnalysisTest(unittest.TestCase):
    def test_signed_wrapping_counts_and_stop_ack_bracket(self):
        counts = [0, 10, 20, 30, 36, 38, 38, 38, 38, 38]
        with TemporaryDirectory() as directory:
            folder = Path(directory)
            manifest = dict(mode="pi-runtime", start_monotonic_s=100, settings=dict(
                backend="mock", rear_track_m=0.15, steering=dict(center_tick=2000, left_tick=1800),
                rear=dict(left_m_per_count=0.001, right_m_per_count=-0.001)))
            (folder / "manifest.json").write_text(json.dumps(manifest), encoding="utf-8")
            events = [dict(type="pi_telemetry", t_s=i / 10 + .015, instance="a", mode="manual" if i < 4 else None,
                           sample=[100 + i / 10, [value, -value % 2**32], 2000],
                           output_qpps=[100, -100] if i < 4 else [0, 0]) for i, value in enumerate(counts)]
            events.insert(4, dict(type="pi_stop", t_s=.39, ack_monotonic_s=100.35, output_cut_confirmed=True))
            (folder / "events.jsonl").write_text("\n".join(map(json.dumps, events)), encoding="utf-8")
            report, rows = analyze_run(folder)
            write_samples(folder / "sample.csv", rows)
            self.assertEqual(report["backend"], "mock")
            self.assertAlmostEqual(report["travel_during_observed_intervals_m"], .038)
            stop, = report["encoder_stop_estimates"]
            self.assertAlmostEqual(stop["ack_t_s"], .35)
            low, high = stop["travel_after_ack_m_range"]
            self.assertAlmostEqual(low, .002)
            self.assertAlmostEqual(high, .008)
            self.assertEqual(rows[-1]["measured_steer_deg"], 0)
            self.assertNotIn("left_pwm_raw", rows[-1])
