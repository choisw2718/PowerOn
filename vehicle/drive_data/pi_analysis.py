"""Analyze Pi samples and distinguish driver acknowledgement from physical rest."""

from bisect import bisect_left, bisect_right
from collections import Counter
import json
from statistics import median

from .analysis import MAX_GAP_S, MOTION_THRESHOLD_MPS, STOP_HOLD_S, derive_motion, finite


def read_sample(entry, origin, rear, steering, track_mm):
    sample_t, (left, right), tick = entry["sample"]
    left_qpps, right_qpps = entry["output_qpps"]
    sample_t = finite(sample_t) - origin
    if any(type(count) is not int or not 0 <= count < 2**32 for count in (left, right)):
        raise ValueError("invalid encoder count")
    if type(tick) is not int or not 0 <= tick <= 4095:
        raise ValueError("invalid steering position")
    center, left_tick = steering.get("center_tick"), steering.get("left_tick")
    angle = None if center is None or left_tick is None else (
        (1 if left_tick > center else -1) * (tick - center) * 360 / 4096
    )
    return dict(connection=entry["instance"], source="pi", receive_t_s=finite(entry["t_s"]),
                sample_t_s_est=sample_t, sample_us=round(sample_t * 1e6),
                left_count=left, right_count=right, left_invalid=None, right_invalid=None, bench=False,
                left_nm_per_count=round(finite(rear["left_m_per_count"]) * 1e9),
                right_nm_per_count=round(finite(rear["right_m_per_count"]) * 1e9), rear_track_mm=track_mm,
                measured_steer_tick=tick, measured_steer_deg=angle, mode=entry["mode"],
                left_target_qpps=int(left_qpps), right_target_qpps=int(right_qpps), fault=entry.get("fault"))


def stop_estimates(rows, cuts, quality):
    times = [row["sample_t_s_est"] for row in rows]
    reports = []
    for index, cut in enumerate(cuts):
        if not cut["acknowledged"]:
            continue
        t = cut["t_s"]
        before = bisect_right(times, t) - 1
        after = bisect_left(times, t)
        if before < 0 or after == len(rows):
            quality["incomplete_stop_windows"] += 1
            continue
        first, next_row = rows[before], rows[after]
        if (first["segment"] != next_row["segment"] or "path_m" not in first
                or t - first["sample_t_s_est"] > MAX_GAP_S):
            quality["incomplete_stop_windows"] += 1
            continue
        speed = first.get("center_speed_mps", 0.0)
        if abs(speed) < MOTION_THRESHOLD_MPS:
            continue
        deadline = cuts[index + 1]["t_s"] if index + 1 < len(cuts) else float("inf")
        last_motion = first
        found = False
        for pos in range(before + 1, len(rows)):
            row, previous = rows[pos], rows[pos - 1]
            now = row["sample_t_s_est"]
            if (row["segment"] != first["segment"] or now >= deadline or now > t and
                    (row["left_target_qpps"] or row["right_target_qpps"])):
                break
            if (row["left_count"], row["right_count"]) != (previous["left_count"], previous["right_count"]):
                last_motion = row
            last_t = last_motion["sample_t_s_est"]
            if now - max(t, last_t) >= STOP_HOLD_S:
                # The driver does not return its exact output transition time.
                # Bracket travel using the encoder samples on either side of the ACK.
                reports.append(dict(ack_t_s=t, start_encoder_speed_mps=speed,
                                    travel_after_ack_m_range=[max(0.0, last_motion["path_m"] - next_row["path_m"]),
                                                              max(0.0, last_motion["path_m"] - first["path_m"])],
                                    last_encoder_change_s=last_t))
                found = True
                break
        if not found:
            quality["incomplete_stop_windows"] += 1
    return reports


def analyze_pi_run(folder, manifest):
    origin = finite(manifest["start_monotonic_s"])
    settings = manifest["settings"]
    rear, steering = settings["rear"], settings["steering"]
    track_mm = round(finite(settings["rear_track_m"]) * 1000)
    rows, cuts = [], []
    quality, faults = Counter(), Counter()
    with (folder / "events.jsonl").open(encoding="utf-8") as stream:
        for line in stream:
            try:
                entry = json.loads(line)
                kind = entry["type"]
                if kind == "pi_telemetry" and entry["sample"] is not None:
                    row = read_sample(entry, origin, rear, steering, track_mm)
                    if row["fault"]:
                        faults[row["fault"]] += 1
                    if not rows or row["sample_t_s_est"] > rows[-1]["sample_t_s_est"]:
                        rows.append(row)
                    else:
                        quality["repeated_or_out_of_order_samples"] += 1
                elif kind in ("pi_stop", "pi_zero_duty"):
                    flag = "output_cut_confirmed" if kind == "pi_stop" else "confirmed"
                    ack = entry.get("ack_monotonic_s")
                    recorded_at = finite(entry["t_s"])
                    cuts.append(dict(t_s=finite(ack) - origin if ack is not None else recorded_at,
                                     recorded_t_s=recorded_at, acknowledged=entry[flag] is True,
                                     reason=entry.get("reason", "zero duty")))
            except (KeyError, TypeError, ValueError, OverflowError):
                quality["unreadable_events"] += 1
    derive_motion(rows, quality)
    cuts.sort(key=lambda cut: cut["t_s"])
    periods = [b["segment_t_s"] - a["segment_t_s"] for a, b in zip(rows, rows[1:])
               if a["segment"] == b["segment"] and b["segment_t_s"] > a["segment_t_s"]]
    travelled = sum(b.get("path_m", 0) - a.get("path_m", 0) for a, b in zip(rows, rows[1:])
                    if a["segment"] == b["segment"])
    stops = stop_estimates(rows, cuts, quality)
    return dict(run_id=manifest.get("run_id"), backend=settings.get("backend", "unknown"),
                run_state=manifest.get("state"), telemetry_samples=len(rows),
                median_telemetry_rate_hz=1 / median(periods) if periods else None,
                scan_count=manifest.get("event_counts", {}).get("scan", 0),
                travel_during_observed_intervals_m=travelled if any("path_m" in row for row in rows) else None,
                peak_abs_encoder_mps=max((abs(row["center_speed_mps"]) for row in rows
                                          if "center_speed_mps" in row), default=None),
                driver_stop_events=cuts, encoder_stop_estimates=stops, fault_samples=dict(faults),
                dropped=manifest.get("dropped"), writer_error=manifest.get("writer_error"), quality=dict(quality)), rows
