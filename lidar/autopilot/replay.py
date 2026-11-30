"""Replay the Pi's drive decisions on a virtual clock and a local command sink."""

from collections import Counter
from dataclasses import asdict
from itertools import chain
import json
import math

from hardware import PARAMETERS
from lidar.acquisition.latest_scan import OVERDUE_SCAN
from lidar.acquisition.serial_scan import ScanInterrupted
from lidar.geometry.scan_geometry import estimate_ray_times

from .planning.continuity import MAX_LEASE_MS
from .runner import (SCAN_GAP_GRACE_S, AutonomyStopped, NanoRejected, check_dual_drive, recorded_rotations,
                     rotation_from_row, run, session_rows, usable_rotation)


class ReplayNano:
    def __init__(self, start, dual_speed_limit):
        self.start = self.now = start
        self.dual_speed_limit = dual_speed_limit
        self.expires_at = None
        self.powered = False
        self.timeline = []

    def record(self, kind, **fields):
        if "scan_end" in fields:
            fields["scan_end_s"] = round(fields.pop("scan_end") - self.start, 6)
        self.timeline.append({"t_s": round(self.now - self.start, 6), "type": kind, **fields})

    def advance(self, stamp):
        if self.expires_at is not None and stamp >= self.expires_at:
            self.now = self.expires_at
            self.record("lease_expired", powered=self.powered)
            self.expires_at, self.powered = None, False
        self.now = stamp

    def request(self, command, expected):
        if command == "LIDAR START":
            self.expires_at = self.now + MAX_LEASE_MS / 1000
            self.record("command", command=command, action="arm")
        elif command == "LIDAR STOP":
            self.expires_at, self.powered = None, False
            self.record("command", command=command, action="stop")
        else:
            _, operation, value, angle, duration = command.split()
            if self.expires_at is None:
                self.record("command", command=command, action="rejected", reason="lease expired")
                raise ScanInterrupted("Lidar command window expired before the fresh scan arrived")
            lidar = PARAMETERS["lidar"]
            dual = self.dual_speed_limit is not None
            magnitude, lease = float(value), int(duration)
            if (operation != ("SPEED" if dual else "DRIVE")
                    or not 0 <= magnitude <= (self.dual_speed_limit if dual else lidar["max_pwm_pct"])
                    or not abs(float(angle)) <= lidar["max_center_steer_deg"]
                    or not 1 <= lease <= MAX_LEASE_MS):
                self.expires_at, self.powered = None, False
                self.record("command", command=command, action="rejected", reason="invalid drive command")
                raise NanoRejected("Rejected: command exceeds the virtual Nano's limits")
            self.powered = magnitude > 0
            self.expires_at = self.now + lease / 1000
            self.record("command", command=command, action="drive" if self.powered else "coast",
                        lease_ms=lease)
        return expected


def session_arrivals(capture, origin):
    for row in session_rows(capture):
        if row.get("type") != "scan":
            continue
        frame = rotation_from_row(row)
        arrival = frame.end
        if origin is not None and "t_s" in row:
            stamp = origin + float(row["t_s"])
            if not math.isfinite(stamp):
                raise ValueError("Recorded scan receive time must be finite")
            arrival = max(frame.end, stamp)
        yield frame, arrival, row.get("usable", True)


def timed_frames(arrivals, nano, delay_s, deadline, *, scan_timing):
    previous_end = next_due = None
    for frame, arrival, marked_usable in arrivals:
        if not all(math.isfinite(stamp) for stamp in (frame.start, frame.end, arrival)):
            raise ValueError("Replay scan times must be finite")
        available = arrival + delay_s
        if available < nano.now:
            raise ValueError("Replay scan arrivals must be in time order")
        if next_due is not None and next_due < min(available, deadline):
            nano.advance(next_due)
            nano.record("scan_overdue")
            next_due = None
            yield OVERDUE_SCAN
        if available >= deadline:
            nano.advance(deadline)
            return
        nano.advance(available)
        if not marked_usable:
            reason = "rejected in the capture"
        elif previous_end is not None and frame.end <= previous_end:
            reason = "scan time did not increase"
        elif not usable_rotation(frame):
            reason = "invalid rotation duration or sweep order"
        else:
            reason = None
        period = frame.end - frame.start
        timing = {}
        if scan_timing and reason is None:
            times = frame.sample_times or estimate_ray_times(frame.samples, frame.start, frame.end)
            timing = {"ray_clock": frame.timing_source, "ray_span_ms": round((times[-1] - times[0]) * 1000, 3)}
        nano.record("scan", scan_end=frame.end, age_ms=round((available - frame.end) * 1000, 3),
                    period_ms=round(period * 1000, 3), points=len(frame.samples),
                    usable=reason is None, reason=reason, **timing)
        if reason is None:
            previous_end = frame.end
            next_due = available + period + SCAN_GAP_GRACE_S
            yield frame


def replay_capture(capture, args, track, speed, poses):
    origin = None
    if args.session:
        manifest = args.session / "manifest.json"
        if manifest.is_file():
            origin = json.loads(manifest.read_text(encoding="utf-8")).get("start_monotonic_s")
            if origin is not None:
                origin = float(origin)
                if not math.isfinite(origin):
                    raise ValueError("Recorded session clock must be finite")
        arrivals = session_arrivals(capture, origin)
    else:
        arrivals = ((frame, frame.end, True) for frame in recorded_rotations(capture))
    first = next(arrivals, None)
    if first is None:
        raise ValueError("No complete rotations in the replay")
    first_frame, first_arrival, _ = first
    start = min(first_frame.start, first_arrival)
    rear = PARAMETERS["dual_rear"]
    configured_limit = rear["max_wheel_speed_mps"] if rear["selected"] else None
    limit = (configured_limit or speed.max_speed) if rear["selected"] else None
    nano = ReplayNano(start, limit)
    check_dual_drive(nano, getattr(args, "dual_speed", False))
    deadline = start + args.seconds if args.seconds else math.inf
    delay_ms = args.replay_delay_ms or 0
    frames = timed_frames(chain((first,), arrivals), nano, delay_ms / 1000, deadline,
                          scan_timing=args.scan_timing)
    reason = "end of capture"
    try:
        run(frames, track, nano, speed_config=speed, deadline=deadline, poses=poses,
            range_offset_mm=args.range_offset_mm, provisional=args.provisional, clock=lambda: nano.now,
            record_event=nano.record, verbose=False)
        if nano.now >= deadline or any(event.get("action") == "deadline" for event in nano.timeline):
            reason = "duration limit"
    except (AutonomyStopped, TimeoutError, ScanInterrupted, NanoRejected) as error:
        reason = str(error)
    if nano.expires_at is not None:
        nano.request("LIDAR STOP", "OK LIDAR STOP")
    counts = Counter(event["type"] for event in nano.timeline)
    gates = Counter(event["action"] for event in nano.timeline if event["type"] == "drive_gate")
    reasons = Counter(event["reason"] for event in nano.timeline if event["type"] == "drive_gate"
                      and event["action"] != "drive")
    commands = Counter(event["action"] for event in nano.timeline if event["type"] == "command")
    return {
        "mode": "offline drive replay",
        "end_reason": reason,
        "input": {"receive_time": "session clock when available" if origin is not None else "scan end",
                  "extra_delay_ms": delay_ms, "elapsed_s": round(nano.now - start, 6)},
        "settings": {"planner": args.planner, "track": asdict(track), "speed": asdict(speed),
                     "provisional": args.provisional,
                     "range_offset_mm": args.range_offset_mm, "pose_input": poses is not None,
                     "rear_drive": "dual_rear" if limit is not None else "single_rear",
                     "virtual_speed_limit_mps": limit},
        "summary": {"scans_seen": counts["scan"],
                    "unusable_scans": sum(not event["usable"] for event in nano.timeline if event["type"] == "scan"),
                    "scan_gaps": counts["scan_overdue"], "lease_expirations": counts["lease_expired"],
                    "gate_actions": dict(gates), "non_drive_reasons": dict(reasons), "commands": dict(commands)},
        "timeline": nano.timeline,
    }
