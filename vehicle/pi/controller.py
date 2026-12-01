"""Single-owner control, measured geometry, and fail-closed actuator output."""

from collections import deque
from contextlib import suppress
from dataclasses import dataclass
import math
import secrets
import threading
import time

from lidar.geometry.scan_geometry import Pose
from lidar.geometry.wheel_odometry import integrate_wheel_distances

from .config import check_number


MANUAL_LEASE_S = 0.35
MAX_SCAN_LEASE_MS = 500
MOTOR_PROGRESS_S = 0.45
MODES = ("manual", "lidar", "ir")


def count_delta(current, previous):
    return (current - previous + 2**31) % 2**32 - 2**31


def wheel_targets(center, steer, wheelbase, track, limit):
    half_track_curvature = track * math.tan(math.radians(steer)) / (2 * wheelbase)
    values = (center * (1 - half_track_curvature), center * (1 + half_track_curvature))
    peak = max(map(abs, values))
    return tuple(value * limit / peak for value in values) if peak > limit else values


@dataclass(frozen=True)
class Setpoint:
    speed_mps: float
    steer_deg: float
    expires: float


class VehicleController:
    def __init__(self, config, rear, steering, *, clock=time.monotonic, event=None):
        self.config = config
        self.instance = secrets.token_hex(8)
        self.rear = rear
        self.steering = steering
        self.clock = clock
        self.event = event or (lambda *_args, **_values: None)
        self.lock = threading.RLock()
        self.owner = self.mode = None
        self.owner_expires = 0.0
        self.sequence = -1
        self.command = None
        self.fault = None
        self.stop_reason = "idle"
        self.sample = None
        self.output = (0, 0)
        self.output_active = False
        self.pose = Pose(0, 0, 0)
        self.poses = deque(maxlen=128)
        self.wheel_mps = None
        self.progress_since = [None, None]

    def claim(self, mode):
        with self.lock:
            self._expire(self.clock())
            if mode not in MODES:
                raise ValueError("unknown control mode")
            if self.fault:
                raise RuntimeError("hardware fault latched; inspect it locally before restarting the service")
            if self.owner is not None:
                raise RuntimeError("another session owns vehicle control")
            if not self.config.commissioned:
                raise RuntimeError("drive locked until hardware commissioning is complete")
            if mode == "lidar" and not self.config.lidar.geometry_ready:
                raise RuntimeError("LiDAR port, vehicle envelope and braking measurements are required")
            if mode == "ir" and not self.config.ir_enabled:
                raise RuntimeError("IR inputs are disabled")
            try:
                self.rear.ready()
                self.steering.activate()
            except (OSError, RuntimeError) as error:
                self._fault(error)
                raise RuntimeError(self.fault) from error
            self.owner = secrets.token_urlsafe(24)
            self.mode = mode
            self.owner_expires = self.clock() + MANUAL_LEASE_S
            self.sequence = -1
            self.stop_reason = None
            self.event("pi_claim", mode=mode)
            return self.owner

    def _require_owner(self, owner):
        self._expire(self.clock())
        if self.owner is None or not isinstance(owner, str) or not secrets.compare_digest(owner, self.owner):
            raise RuntimeError("session does not own an active vehicle lease")

    def owns(self, owner):
        with self.lock:
            self._expire(self.clock())
            return self.owner is not None and owner == self.owner

    def autonomy_confirmed(self, owner):
        with self.lock:
            return self.owns(owner) and self.sequence >= 0

    def heartbeat(self, owner, sequence):
        with self.lock:
            self._require_owner(owner)
            self._sequence(sequence)
            self.owner_expires = self.clock() + MANUAL_LEASE_S

    def _sequence(self, sequence):
        if type(sequence) is not int or not self.sequence < sequence < 2**53:
            raise ValueError("sequence must increase within a vehicle lease")
        self.sequence = sequence

    def drive(self, owner, sequence, speed, steer):
        with self.lock:
            self._require_owner(owner)
            if self.mode != "manual":
                raise RuntimeError("manual commands require a manual lease")
            now = self.clock()
            pending = self._setpoint(speed, steer, now + MANUAL_LEASE_S)
            self._sequence(sequence)
            self.owner_expires = pending.expires
            self.command = pending

    def autonomy_drive(self, owner, speed, steer, lease_ms):
        with self.lock:
            self._require_owner(owner)
            if self.mode not in ("lidar", "ir"):
                raise RuntimeError("autonomous commands require an autonomous lease")
            if self.sequence < 0:
                raise RuntimeError("autonomous movement requires the first operator heartbeat")
            check_number("autonomous speed", speed, 0, self.config.max_center_mps)
            if type(lease_ms) is not int or not 1 <= lease_ms <= MAX_SCAN_LEASE_MS:
                raise ValueError("invalid sensor lease in milliseconds")
            self.command = self._setpoint(speed, steer, self.clock() + lease_ms / 1000)

    def _setpoint(self, speed, steer, expiry):
        maximum = self.config.max_center_mps
        check_number("speed_mps", speed, -maximum, maximum)
        self.config.steering.target(steer)  # measured left/right limits
        return Setpoint(speed, steer, expiry)

    def _expire(self, now):
        if self.owner is not None:
            if now >= self.owner_expires:
                self._stop("operator lease expired")
            elif self.command is not None and now >= self.command.expires:
                self._stop("drive command expired")

    def _stop(self, reason):
        was_active = self.owner is not None
        self.owner = self.mode = self.command = None
        self.owner_expires = 0.0
        self.output = (0, 0)
        self.output_active = False
        self.progress_since = [None, None]
        self.stop_reason = reason
        if was_active:
            ack_at = None
            try:
                self.rear.stop()
                ack_at = self.clock()
            except (OSError, RuntimeError) as error:
                self.fault = f"rear output stop unconfirmed: {error}"
            try:
                self.steering.release()
            except (OSError, RuntimeError) as error:
                self.fault = self.fault or f"steering release unconfirmed: {error}"
            self.event("pi_stop", reason=reason, output_cut_confirmed=ack_at is not None,
                       ack_monotonic_s=ack_at, fault=self.fault, sample=self.sample,
                       output_evidence="GPIO command acknowledgement; measure physical output")

    def stop(self, reason="operator stop", *, owner=None):
        with self.lock:
            if owner is None or self.owner == owner:
                self._stop(reason)

    def _fault(self, error):
        self.fault = str(error)
        if self.owner is None:
            # Also attempt zero output on a partial arming failure. Do not
            # continue polling a faulted driver: reads may feed its watchdog.
            with suppress(OSError, RuntimeError):
                self.rear.stop()
            with suppress(OSError, RuntimeError):
                self.steering.release()
        self._stop("hardware fault")

    def step(self):
        with self.lock:
            self._expire(self.clock())
            if self.fault is not None:
                return
            try:
                counts = self.rear.counts()
                tick = self.steering.position()
                now = self.clock()
                self._update_feedback(now, counts, tick)
                self._expire(now)
                if self.owner is not None and self.command is not None:
                    self._apply(tick)
            except (OSError, RuntimeError, ValueError) as error:
                self._fault(error)

    def _update_feedback(self, now, counts, tick):
        previous = self.sample
        self.sample = (now, counts, tick)
        if not self.config.commissioned:
            return
        if previous is None:
            self.poses.append((now, Pose(0, 0, 0, self.config.steering.angle(tick))))
            return
        before, old, _ = previous
        span = now - before
        if span <= 0:
            return
        deltas = tuple(count_delta(after, start) for after, start in zip(counts, old))
        scales = self.config.rear.scales
        travel = tuple(delta * scale for delta, scale in zip(deltas, scales))
        if self.owner is not None:
            for index, (distance, qpps, scale) in enumerate(zip(travel, self.output, scales)):
                if abs(distance) > 1.25 * self.config.rear.max_wheel_mps * span + 2 * abs(scale):
                    raise OSError("encoder discontinuity or wheel overspeed")
                if abs(qpps) < 8:
                    self.progress_since[index] = None
                elif self.progress_since[index] is None or deltas[index] * qpps > 0:
                    self.progress_since[index] = now
                elif now - self.progress_since[index] >= MOTOR_PROGRESS_S:
                    raise OSError(f"rear wheel {index + 1} did not report forward progress for its command")
        self.pose = integrate_wheel_distances(self.pose, *travel, self.config.rear_track_m)
        self.poses.append((now, Pose(self.pose.x, self.pose.y, self.pose.yaw, self.config.steering.angle(tick))))
        self.wheel_mps = tuple(value / span for value in travel)

    def _apply(self, tick):
        settings = self.config
        command = self.command
        if not min(settings.steering.left_tick, settings.steering.right_tick) <= tick <= max(
                settings.steering.left_tick, settings.steering.right_tick):
            raise OSError("measured steering left the calibrated interval")
        self.steering.move(settings.steering.target(command.steer_deg))
        # A USB write can consume the remaining command lifetime.
        self._expire(self.clock())
        if self.owner is None:
            return
        if command.speed_mps == 0:
            if self.output_active:
                self.rear.stop()
                self.event("pi_zero_duty", sample=self.sample, confirmed=True, ack_monotonic_s=self.clock())
            self.output_active = False
            self.output = (0, 0)
            return
        limits = wheel_targets(command.speed_mps, settings.steering.angle(tick), settings.wheelbase_m,
                               settings.rear_track_m, settings.rear.max_wheel_mps)
        self.output = tuple(round(speed / scale) for speed, scale in zip(limits, settings.rear.scales))
        self.rear.speed(*self.output)
        self.output_active = True

    def status(self):
        with self.lock:
            self._expire(self.clock())
            return {
                "commissioned": self.config.commissioned,
                "instance": self.instance,
                "mode": self.mode, "fault": self.fault, "stop_reason": self.stop_reason,
                "max_center_mps": self.config.max_center_mps,
                "steer_limits_deg": (self.config.steering.limits_deg
                                     if self.config.steering.center_tick is not None else None),
                "rear_gpio_duty": getattr(self.rear, "duty", None),
                "output_verification": "software command acknowledgement",
                "sample": self.sample, "wheel_mps": self.wheel_mps, "output_qpps": self.output,
                "pose": (self.pose.x, self.pose.y, self.pose.yaw),
            }

    def close(self):
        self.stop("service stopping")
        try:
            self.rear.close()
        finally:
            self.steering.close()
