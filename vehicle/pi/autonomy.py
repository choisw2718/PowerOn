"""Run LiDAR planning on the vehicle with a local, deadline-bound actuator lease."""

from bisect import bisect_left, bisect_right
from contextlib import closing
from dataclasses import replace
import math
import threading
import time

from lidar.autopilot.motion.speed_control import SpeedConfig
from lidar.autopilot.planning.wall_track import TrackConfig
from lidar.geometry.scan_geometry import PoseUnavailable
from .ir import IrPath


class LivePoses:
    def __init__(self, controller):
        self.control = controller
        self.times, self.poses = (), ()

    def window(self, start, end, *, wait_until=0):
        if not math.isfinite(start) or not math.isfinite(end) or end <= start:
            raise PoseUnavailable("invalid rotation window")
        while True:
            with self.control.lock:
                items = tuple(self.control.poses)
            if items and items[-1][0] >= end:
                break
            remaining = wait_until - time.monotonic()
            if remaining <= 0:
                raise PoseUnavailable("wheel measurements have not reached scan end")
            time.sleep(min(0.004, remaining))
        self.times, self.poses = zip(*items)
        first = bisect_right(self.times, start) - 1
        last = bisect_left(self.times, end)
        window = self.times[first:last + 1]
        if first < 0 or any(b - a > 0.06 for a, b in zip(window, window[1:])):
            raise PoseUnavailable("wheel measurements do not cover the sweep at 60 ms intervals")
        return window, self.poses[first:last + 1]


class LeaseStop:
    def __init__(self, control, owner, shutdown):
        self.control, self.owner, self.shutdown = control, owner, shutdown

    def is_set(self):
        return self.shutdown.is_set() or not self.control.owns(self.owner)

    def wait_for_operator(self):
        while not self.is_set():
            if self.control.autonomy_confirmed(self.owner):
                return True
            self.shutdown.wait(0.01)
        return False


class PlannerOutput:
    """Adapt the existing planning loop's drive callbacks without a network hop."""

    lidar_telemetry = False

    def __init__(self, controller, owner):
        self.control, self.owner = controller, owner
        self.dual_speed_limit = controller.config.max_center_mps

    def request(self, command, expected, **_):
        parts = command.split()
        if parts == ["LIDAR", "START"]:
            if not self.control.owns(self.owner):
                raise RuntimeError("LiDAR session ended")
        elif parts[:2] == ["LIDAR", "SPEED"] and len(parts) == 5:
            self.control.autonomy_drive(self.owner, float(parts[2]), float(parts[3]), int(parts[4]))
        elif parts == ["LIDAR", "STOP"]:
            self.control.stop("LiDAR stop", owner=self.owner)
        else:
            raise ValueError("unsupported local drive request")
        return expected


def settings(config):
    lidar = config.lidar
    smaller_angle = min(config.steering.limits_deg)
    steer_radius = config.wheelbase_m / math.tan(math.radians(smaller_angle))
    track = replace(TrackConfig(), forward_angle=lidar.forward_deg, wheelbase=config.wheelbase_m,
                    sensor_ahead=lidar.sensor_ahead_m, width=lidar.body_width_m, front=lidar.front_m,
                    rear=lidar.rear_m, stop_distance=lidar.stop_distance_m,
                    min_turn_radius=max(lidar.turn_radius_m, steer_radius),
                    prefer_corner_clearance=True, follow_route=True)
    speed = replace(SpeedConfig(), max_speed=config.max_center_mps,
                    acceleration=lidar.acceleration_mps2, deceleration=lidar.deceleration_mps2,
                    lateral_accel=lidar.lateral_mps2, delay_ms=lidar.delay_ms,
                    steering_delay_ms=lidar.delay_ms, propulsion_delay_ms=lidar.delay_ms,
                    speed_error_mps=config.max_center_mps)
    return track, speed


class Autonomy:
    def __init__(self, controller, *, lidar_source=None, ir_monitor=None, sink=None):
        self.control = controller
        self.source = lidar_source or self.lidar_rotations
        self.sink = sink or (lambda *_args, **_values: None)
        self.shutdown = threading.Event()
        self.worker = None
        self.ir = ir_monitor
        self.ir_library = None
        self.ir_library_error = None
        if self.ir is not None and self.control.config.ir.ready:
            try:
                # Native library loading can stall the Python threads. Do it before accepting any leases.
                self.ir_library = IrPath.load_library(self.control.config.ir.library)
            except (OSError, AttributeError) as error:
                self.ir_library_error = str(error)

    def busy(self):
        return self.worker is not None and self.worker.is_alive()

    def check_start(self, mode):
        if mode == "ir" and self.ir_library is None:
            if self.ir_library_error:
                raise RuntimeError(f"IR library failed to load: {self.ir_library_error}")
            raise RuntimeError("IR autonomy needs ADS1115, measured curves, geometry and the IR library")
        if self.busy():
            raise RuntimeError("previous sensing session is still closing")

    def start(self, mode, owner):
        target = self._run if mode == "lidar" else self._run_ir
        self.worker = threading.Thread(target=target, args=(owner,), name=f"pi-{mode}-auto", daemon=True)
        self.worker.start()

    def lidar_rotations(self, stop):
        from lidar.acquisition.serial_scan import scan_chunks
        from lidar.autopilot.runner import live_rotations

        reader_stop = threading.Event()
        yield from live_rotations(scan_chunks(self.control.config.lidar.port, reader_stop), True,
                                  stop=stop, reader_stop=reader_stop)

    def _run(self, owner):
        from lidar.autopilot.runner import DriveProgress, run

        stop = LeaseStop(self.control, owner, self.shutdown)
        reason = "LiDAR run ended"
        try:
            if not stop.wait_for_operator():
                return
            track, speed = settings(self.control.config)
            with closing(self.source(stop)) as frames:
                run(frames, track, PlannerOutput(self.control, owner), speed_config=speed,
                    progress=DriveProgress(), poses=LivePoses(self.control),
                    range_offset_mm=self.control.config.lidar.offset_mm,
                    clock=self.control.clock, record_event=self.sink, verbose=False, startup_pose_wait_s=0.6)
        except Exception as error:
            reason = f"LiDAR stopped: {error}"
        finally:
            self.control.stop(reason, owner=owner)
            self.sink("autonomy_end", reason=reason)

    def _run_ir(self, owner):
        stop = LeaseStop(self.control, owner, self.shutdown)
        config = self.control.config
        reason = "IR run ended"
        try:
            if not stop.wait_for_operator():
                return
            with closing(IrPath(config.ir, min(config.steering.limits_deg), self.ir_library)) as path:
                previous = None
                startup_deadline = time.monotonic() + 0.30
                while not stop.is_set():
                    reading = self.ir.latest
                    now = time.monotonic()
                    if reading is None or now - reading[0] >= 0.18:
                        if previous is None and now < startup_deadline:
                            self.shutdown.wait(0.015)
                            continue
                        raise OSError("IR sampling unavailable")
                    stamp, _, distances = reading
                    if stamp != previous:
                        previous = stamp
                        duty, steer, turning, state, fault = path.update(stamp, distances)
                        if fault is not None:
                            raise RuntimeError(fault)
                        left, right = config.steering.limits_deg
                        steer = min(left, max(-right, steer))
                        measured = self.control.status()["sample"]
                        if measured is None:
                            raise OSError("steering feedback unavailable")
                        angle = config.steering.angle(measured[2])
                        speed = min(config.max_center_mps, config.ir.speed_mps) * duty / 100
                        if turning and abs(angle - steer) > 2:
                            speed = 0.0
                        lease_ms = math.floor(1000 * (stamp + 0.18 - time.monotonic()))
                        if lease_ms < 1:
                            raise OSError("IR measurement expired before issuing a command")
                        self.control.autonomy_drive(owner, speed, steer, lease_ms)
                        self.sink("ir_plan", state=state, distance_mm=distances, speed_mps=speed, steer_deg=steer)
                    self.shutdown.wait(0.015)
        except Exception as error:
            reason = f"IR stopped: {error}"
        finally:
            self.control.stop(reason, owner=owner)
            self.sink("autonomy_end", reason=reason)

    def close(self):
        self.shutdown.set()
        if self.worker is not None:
            self.worker.join(timeout=2)
