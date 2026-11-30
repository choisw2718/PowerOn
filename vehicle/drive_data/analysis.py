"""Derive drive measurements from recorded Nano samples and optional external distances."""

from bisect import bisect_left
from collections import Counter, deque
import csv
import json
import math
from statistics import median

from hardware import straight_encoder_scales


PAIRS = {
    "count": ("left_count", "right_count"),
    "invalid": ("left_invalid", "right_invalid"),
    "speed_mmps": ("left_speed_mmps", "right_speed_mmps"),
    "target_mmps": ("left_target_mmps", "right_target_mmps"),
    "pwm": ("left_pwm_raw", "right_pwm_raw"),
    "steer_mdeg": ("steer_request_mdeg", "steer_applied_mdeg"),
    "wheel_mdeg": ("front_left_goal_mdeg", "front_right_goal_mdeg"),
    "servo_us": ("d5_goal_us", "d6_goal_us"),
}
INTEGER_FIELDS = ("sample_us", "reply_us", "cut", "cut_us", "request_mmps", "ramp_mmps",
                  "steer_ready", "steer_limited", "armed", "bench")
CSV_FIELDS = (
    "connection", "source", "receive_t_s", "sample_t_s_est", "poll_round_trip_s",
    "lidar_command_round_trip_s",
    *INTEGER_FIELDS, *(key for keys in PAIRS.values() for key in keys), "steering", "fault",
    "left_nm_per_count", "right_nm_per_count", "rear_track_mm", "profile_bus_mv",
    "segment", "segment_t_s", "left_travel_count", "right_travel_count",
    "left_travel_m", "right_travel_m", "path_m",
    "center_speed_mps", "center_accel_mps2", "encoder_yaw_rate_rad_s",
)
MAX_GAP_S = 0.25
SPEED_WINDOW_S = 0.18
STOP_HOLD_S = 0.35
MOTION_THRESHOLD_MPS = 0.03


def fields(line):
    return dict(token.split("=", 1) for token in line.split()[1:] if "=" in token)


def pair(values, key):
    left, right = values[key].split(",")
    return int(left), int(right)


def delta_u32(value, previous):
    return (value - previous) & 0xffffffff


def delta_count(value, previous):
    return (value - previous + 0x80000000) % 0x100000000 - 0x80000000


def finite(value):
    number = float(value)
    if not math.isfinite(number):
        raise ValueError("Expected a finite number")
    return number


def load_run(folder, manifest=None):
    if manifest is None:
        manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    config, polls = {}, {}
    rows, marks, legacy_speeds = [], [], []
    lidar_stops = []
    faults, quality = Counter(), Counter()
    with (folder / "events.jsonl").open(encoding="utf-8") as stream:
        for line in stream:
            try:
                entry = json.loads(line)
                kind, stamp = entry["type"], finite(entry["t_s"])
                connection = entry.get("connection", "unknown")
                if kind == "operator_mark":
                    marks.append({"number": entry["number"], "t_s": stamp})
                elif kind == "lidar_stop":
                    stop = {"t_s": stamp, "confirmed": entry["confirmed"], "reason": entry["reason"]}
                    if "error" in entry:
                        stop["error"] = entry["error"]
                    lidar_stops.append(stop)
                elif kind == "nano_command":
                    command = entry["command"]
                    if command == "TELEMETRY":
                        polls[connection, "poll"] = stamp
                    elif command.startswith("LIDAR SPEED ") and command.endswith(" T"):
                        polls[connection, "lidar_ack"] = stamp
                elif kind == "nano_reply":
                    reply = entry["line"]
                    values = fields(reply)
                    if reply.startswith("STATUS ") and values.get("telemetry") == "1":
                        config[connection] = (*pair(values, "encoder_nm_per_count"),
                                              int(values["rear_track_mm"]), int(values["profile_bus_mv"]))
                    elif reply.startswith(("TELEMETRY ", "OK LIDAR SPEED LEASE ")):
                        source = "poll" if reply.startswith("TELEMETRY ") else "lidar_ack"
                        row = {key: int(values[key]) for key in INTEGER_FIELDS}
                        for wire, names in PAIRS.items():
                            row.update(zip(names, pair(values, wire)))
                        start = polls.pop((connection, source), None)
                        rtt = stamp - start if start is not None and stamp >= start else None
                        age = delta_u32(row["reply_us"], row["sample_us"]) / 1e6
                        estimated = stamp - age - (rtt or 0) / 2 if age <= MAX_GAP_S else None
                        left, right, track, bus = config.get(connection, (0, 0, 0, 0))
                        row.update(connection=connection, source=source, receive_t_s=stamp,
                                   sample_t_s_est=estimated, poll_round_trip_s=rtt if source == "poll" else None,
                                   lidar_command_round_trip_s=rtt if source == "lidar_ack" else None,
                                   left_nm_per_count=left, right_nm_per_count=right,
                                   rear_track_mm=track, profile_bus_mv=bus, steering=values["steering"],
                                   fault=values["fault"])
                        rows.append(row)
                        if row["fault"] != "none":
                            faults[row["fault"]] += 1
                    elif reply.startswith("OK SPEED ") and "speed_mmps" in values:
                        left, right = pair(values, "speed_mmps")
                        legacy_speeds.append((left + right) / 2000)
                    elif reply.startswith("ERR "):
                        quality["nano_error_replies"] += 1
                elif kind == "telemetry_paused":
                    quality["telemetry_timeouts"] += 1
            except (KeyError, TypeError, ValueError, OverflowError):
                quality["unreadable_events"] += 1
    return manifest, rows, marks, legacy_speeds, faults, quality, lidar_stops


def derive_motion(rows, quality):
    """Integrate signed wheel counts inside continuous, calibrated sections only."""
    previous = None
    history = deque()
    segment = 0
    for row in rows:
        scale = (row["left_nm_per_count"], row["right_nm_per_count"])
        if not all(scale):
            quality["rows_without_encoder_scale"] += 1
        dt, same_stream, clean = 0.0, False, False
        if previous is not None and row["connection"] == previous["connection"]:
            dt = delta_u32(row["sample_us"], previous["sample_us"]) / 1e6
            same_stream = (dt <= MAX_GAP_S and
                           0 <= row["receive_t_s"] - previous["receive_t_s"] <= 2 * MAX_GAP_S)
            clean = all(row[wheel + "_invalid"] == previous[wheel + "_invalid"] for wheel in ("left", "right"))
            if not clean:
                quality["intervals_with_invalid_transitions"] += 1
            if dt == 0:
                quality["repeated_sample_times"] += 1
            if not same_stream:
                quality["sample_gaps"] += 1
        if not (same_stream and clean
                and scale == (previous["left_nm_per_count"], previous["right_nm_per_count"])):
            segment += 1
            row.update(segment=segment, segment_t_s=0.0, left_travel_count=0, right_travel_count=0)
            history.clear()
            if all(scale):
                row.update(left_travel_m=0.0, right_travel_m=0.0, path_m=0.0)
        else:
            left = delta_count(row["left_count"], previous["left_count"])
            right = delta_count(row["right_count"], previous["right_count"])
            row.update(segment=segment, segment_t_s=previous["segment_t_s"] + dt,
                       left_travel_count=previous["left_travel_count"] + left,
                       right_travel_count=previous["right_travel_count"] + right)
            if all(scale):
                row.update(left_travel_m=row["left_travel_count"] * scale[0] / 1e9,
                           right_travel_m=row["right_travel_count"] * scale[1] / 1e9,
                           path_m=previous["path_m"] + abs((left * scale[0] + right * scale[1]) / 2e9))
        if all(scale) and not (same_stream and dt == 0):
            if previous is not None and row["bench"] != previous["bench"]:
                history.clear()
            average_motion(row, history)
        previous = row


def center_travel(row):
    return (row["left_travel_m"] + row["right_travel_m"]) / 2


def average_motion(row, history):
    t = row["segment_t_s"]
    while len(history) > 1 and t - history[1]["segment_t_s"] >= SPEED_WINDOW_S:
        history.popleft()
    if history and t - history[0]["segment_t_s"] >= SPEED_WINDOW_S:
        first = history[0]
        dt = t - first["segment_t_s"]
        row["center_speed_mps"] = (center_travel(row) - center_travel(first)) / dt
        if row["rear_track_mm"] > 0:
            left = row["left_travel_m"] - first["left_travel_m"]
            right = row["right_travel_m"] - first["right_travel_m"]
            row["encoder_yaw_rate_rad_s"] = 1000 * (right - left) / (row["rear_track_mm"] * dt)
        if "center_speed_mps" in first:
            row["center_accel_mps2"] = (row["center_speed_mps"] - first["center_speed_mps"]) / dt
    history.append(row)


def measure_stops(rows, quality):
    """Use the board's output-cut time and subsequent count plateau."""
    stops = []
    active_stop = None
    previous = None
    for row in rows:
        t = row["segment_t_s"]
        new_cut = (previous is not None and row["connection"] == previous["connection"]
                   and delta_u32(row["cut"], previous["cut"]) == 1)
        countdown = delta_u32(row["sample_us"], row["cut_us"]) / 1e6
        if active_stop and (row["segment"] != previous["segment"] or new_cut or row["armed"] or row["bench"]):
            quality["incomplete_stop_windows"] += 1
            active_stop = None
        if new_cut and previous["armed"] and not previous["bench"] and not row["armed"]:
            speed = previous.get("center_speed_mps",
                                 (previous["left_speed_mmps"] + previous["right_speed_mmps"]) / 2000)
            if (row["segment"] == previous["segment"] and speed is not None
                    and "path_m" in row and abs(speed) >= MOTION_THRESHOLD_MPS):
                active_stop = {
                    "connection": row["connection"],
                    "cut_sequence": row["cut"], "fault": row["fault"],
                    "start_speed_mps": speed,
                }
        if active_stop is not None and "start_t" not in active_stop and countdown <= MAX_GAP_S:
            interval = t - previous["segment_t_s"]
            if countdown > interval + 1e-6:
                quality["incomplete_stop_windows"] += 1
                active_stop = None
            else:
                fraction = min(1.0, countdown / interval) if interval else 0.0
                start = row["path_m"] - fraction * (row["path_m"] - previous["path_m"])
                estimated = row["sample_t_s_est"]
                active_stop.update(cut_sample_t_s_est=estimated - countdown if estimated is not None else None,
                                   start_t=t - countdown, start_path=start,
                                   last_motion_t=t, last_path=row["path_m"])
        if active_stop is not None and "start_t" in active_stop:
            if row["path_m"] > active_stop["last_path"] or (previous and
                    (row["left_count"], row["right_count"]) != (previous["left_count"], previous["right_count"])):
                active_stop.update(last_motion_t=t, last_path=row["path_m"])
            if t - active_stop["last_motion_t"] >= STOP_HOLD_S:
                duration = max(0.0, active_stop["last_motion_t"] - active_stop["start_t"])
                distance = active_stop["last_path"] - active_stop["start_path"]
                stops.append({key: active_stop[key] for key in (
                    "connection", "cut_sample_t_s_est", "cut_sequence", "fault", "start_speed_mps"
                )} | {"travel_after_cut_m": distance, "time_to_last_count_s": duration,
                      "mean_speed_loss_mps2": abs(active_stop["start_speed_mps"]) / duration if duration else None})
                active_stop = None
        previous = row
    if active_stop:
        quality["incomplete_stop_windows"] += 1
    return stops


def read_reference(path, offset):
    samples = []
    with path.open(newline="", encoding="utf-8-sig") as stream:
        reader = csv.DictReader(stream)
        if not {"t_s", "distance_m"} <= set(reader.fieldnames or ()):
            raise ValueError("Reference CSV needs t_s,distance_m columns.")
        for line, row in enumerate(reader, 2):
            try:
                t = finite(finite(row["t_s"]) + offset)
                distance = finite(row["distance_m"])
            except (TypeError, ValueError) as error:
                raise ValueError(f"Invalid reference CSV row {line}.") from error
            if samples and t <= samples[-1][0]:
                raise ValueError(f"Reference times must increase (row {line}).")
            samples.append((t, distance))
    if len(samples) < 2:
        raise ValueError("Reference CSV needs at least two samples.")
    return samples


def compare_reference(rows, reference, offset):
    t0, distance0 = reference[0]
    t1, distance1 = reference[-1]
    measured = distance1 - distance0
    velocities = []
    window = deque()
    for index, (t, distance) in enumerate(reference):
        if index and t - reference[index - 1][0] > MAX_GAP_S:
            window.clear()
        while len(window) > 1 and t - window[1][0] >= SPEED_WINDOW_S:
            window.popleft()
        if window and t - window[0][0] >= SPEED_WINDOW_S:
            velocities.append((distance - window[0][1]) / (t - window[0][0]))
        window.append((t, distance))
    result = {"time_offset_s": offset, "samples": len(reference), "signed_travel_m": measured,
              "peak_abs_speed_mps": max(map(abs, velocities), default=None),
              "peak_forward_speed_mps": max((v for v in velocities if v > 0), default=None),
              "signed_m_per_raw_count_candidate": None,
              "signed_encoder_scale_multiplier": None}
    length = sum(abs(b[1] - a[1]) for a, b in zip(reference, reference[1:]))
    if abs(measured) < 0.20 or length > 1.05 * abs(measured):
        return result | {"scale_status": "reference_needs_monotonic_straight_travel_of_at_least_0.20m"}
    timed = sorted((row for row in rows if row["sample_t_s_est"] is not None),
                   key=lambda row: row["sample_t_s_est"])
    times = [row["sample_t_s_est"] for row in timed]
    first = bisect_left(times, t0)
    last = bisect_left(times, t1)
    if not times or t0 < times[0] or last == len(times):
        return result | {"scale_status": "no_complete_time_overlap"}
    segment = timed[max(0, first - 1):last + 1]
    if (len({row["segment"] for row in segment}) != 1
            or any(abs(row["steer_applied_mdeg"]) > 2000 or row["bench"]
                   for row in segment)):
        return result | {"scale_status": "encoder_window_requires_continuous_straight_data"}

    def distance_at(index, t, field):
        if t == times[index]:
            return timed[index][field]
        before, after = timed[index - 1], timed[index]
        fraction = (t - times[index - 1]) / (times[index] - times[index - 1])
        return before[field] + fraction * (after[field] - before[field])

    counts = [distance_at(last, t1, key) - distance_at(first, t0, key)
              for key in ("left_travel_count", "right_travel_count")]
    if any(abs(count) < 10 for count in counts):
        return result | {"scale_status": "insufficient_encoder_travel"}
    candidate = [measured / count for count in counts]
    current = [segment[0][f"{wheel}_nm_per_count"] / 1e9 for wheel in ("left", "right")]
    return result | {
        "scale_status": "candidate_from_reference", "signed_raw_count_change": counts,
        "signed_m_per_raw_count_candidate": candidate,
        "signed_encoder_scale_multiplier": [new / old if old else None for new, old in zip(candidate, current)],
    }


def straight_push_calibration(rows, distance_m):
    """Use one dedicated unpowered roll, with both ends captured at rest."""
    if (len(rows) < 2 or rows[0]["segment"] != rows[-1]["segment"]
            or any(row["armed"] or row["bench"] or row["fault"] != "none"
                   or abs(row["steer_applied_mdeg"]) > 2000 for row in rows)):
        raise ValueError("Record one continuous unpowered forward push with centred steering")
    result = {"straight_distance_m": distance_m}
    for side in ("left", "right"):
        field = f"{side}_travel_count"
        start, end = rows[0][field], rows[-1][field]
        if start == end:
            raise ValueError(f"No net {side} encoder travel in the forward push")
        first_move = next(i for i, row in enumerate(rows) if row[field] != start)
        last_move = next(i + 1 for i in reversed(range(len(rows))) if rows[i][field] != end)
        if (rows[first_move - 1]["segment_t_s"] - rows[0]["segment_t_s"] < STOP_HOLD_S
                or rows[-1]["segment_t_s"] - rows[last_move]["segment_t_s"] < STOP_HOLD_S):
            raise ValueError(f"Hold the car still before and after the push and check the {side} encoder")
        change = end - start
        if any((b[field] - a[field]) * change < 0 for a, b in zip(rows, rows[1:])):
            raise ValueError(f"The {side} encoder reversed during the forward push")
        result[f"{side}_straight_counts"] = change
    scales = straight_encoder_scales(result)
    return {"dual_rear_inputs": result, "signed_m_per_raw_count": scales}


def analyze_run(folder, reference_csv=None, reference_offset_s=0.0, *, straight_distance_m=None):
    manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    if manifest.get("mode") == "pi-runtime":
        from .pi_analysis import analyze_pi_run

        if reference_csv is not None or straight_distance_m is not None:
            raise ValueError("Pi wheel calibration uses vehicle.remote calibrate-rear")
        return analyze_pi_run(folder, manifest)
    manifest, rows, marks, legacy, faults, quality, lidar_stops = load_run(folder, manifest)
    if (straight_distance_m is None and reference_csv is None and manifest.get("mode") == "encoder-calibration"
            and manifest.get("state") == "closed"):
        straight_distance_m = manifest.get("straight_distance_m")
    derive_motion(rows, quality)
    stops = measure_stops(rows, quality)
    motion = [row for row in rows if row["armed"] and row["request_mmps"] and not row["bench"]
              and "center_speed_mps" in row]
    forward = [row for row in motion if row["request_mmps"] > 0]
    accel = [row["center_accel_mps2"] for row in forward if "center_accel_mps2" in row]
    rtts = [1000 * row["poll_round_trip_s"] for row in rows if row["poll_round_trip_s"] is not None]
    lidar_rtts = [1000 * row["lidar_command_round_trip_s"] for row in rows
                 if row["lidar_command_round_trip_s"] is not None]
    periods = [b["segment_t_s"] - a["segment_t_s"] for a, b in zip(rows, rows[1:])
               if a["segment"] == b["segment"] and b["segment_t_s"] > a["segment_t_s"]]
    tracking = {}
    for wheel in ("left", "right"):
        errors = [(row[f"{wheel}_target_mmps"] - row[f"{wheel}_speed_mmps"]) / 1000 for row in motion]
        tracking[wheel] = math.sqrt(sum(error * error for error in errors) / len(errors)) if errors else None
    report = {
        "run_id": manifest.get("run_id"), "hardware_revision": manifest.get("hardware_revision"),
        "change_note": manifest.get("change_note"), "run_state": manifest.get("state"),
        "dropped": manifest.get("dropped"), "writer_error": manifest.get("writer_error"),
        "telemetry_samples": len(rows), "scan_count": manifest.get("event_counts", {}).get("scan", 0),
        "telemetry_samples_by_source": dict(Counter(row["source"] for row in rows)),
        "lidar_stop_commands": lidar_stops,
        "operator_marks": marks, "fault_samples": dict(faults), "quality": dict(quality),
        "median_poll_round_trip_ms": median(rtts) if rtts else None,
        "median_lidar_command_round_trip_ms": median(lidar_rtts) if lidar_rtts else None,
        "median_telemetry_rate_hz": 1 / median(periods) if periods else None,
        "wheel_tracking_rms_mps": tracking,
        "peak_forward_encoder_mps": max((row["center_speed_mps"] for row in forward), default=None),
        "peak_reverse_encoder_mps": max((-row["center_speed_mps"] for row in motion if row["request_mmps"] < 0),
                                        default=None),
        "peak_firmware_reported_abs_mps": max(map(abs, legacy), default=None),
        "peak_forward_accel_mps2": max((a for a in accel if a > 0), default=None),
        "travel_during_observed_intervals_m": sum(
            b.get("path_m", 0) - a.get("path_m", 0) for a, b in zip(rows, rows[1:])
            if a["segment"] == b["segment"]) if any("path_m" in row for row in rows) else None,
        "stops": stops, "max_observed_travel_after_cut_m": max(
            (stop["travel_after_cut_m"] for stop in stops), default=None),
        "notes": [
            "Measured bounds apply to this run and its recorded conditions. Encoder speed is wheel-based.",
            "Stopping distance begins at board output cut; add sensing and command delay for planning.",
            "Steering angles and servo pulses are goals. Bus voltage is a configured value.",
        ],
    }
    if reference_csv is not None:
        report["reference"] = compare_reference(rows, read_reference(reference_csv, reference_offset_s),
                                                reference_offset_s)
    coast = [stop["mean_speed_loss_mps2"] for stop in stops if stop["mean_speed_loss_mps2"] is not None]
    reference = report.get("reference", {})
    report["calibration_evidence"] = {
        "observed_max_forward_reference_mps": reference.get("peak_forward_speed_mps"),
        "observed_min_mean_coast_decel_mps2": min(coast, default=None),
        "signed_m_per_raw_count_candidate_by_wheel": reference.get("signed_m_per_raw_count_candidate"),
        "signed_encoder_scale_multiplier_by_wheel": reference.get("signed_encoder_scale_multiplier"),
    }
    if straight_distance_m is not None:
        report["straight_push"] = straight_push_calibration(rows, straight_distance_m)
    return report, rows


def write_samples(path, rows):
    pi_columns = ("measured_steer_tick", "measured_steer_deg", "mode", "left_target_qpps", "right_target_qpps")
    columns = CSV_FIELDS + pi_columns if rows and rows[0]["source"] == "pi" else CSV_FIELDS
    with path.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)
