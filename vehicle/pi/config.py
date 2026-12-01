"""Configuration for the Pi control stack. Missing measurements lock real drive."""

from dataclasses import dataclass, field
import math
from pathlib import Path
import tomllib


def check_number(name, value, minimum, maximum):
    if type(value) not in (int, float) or not math.isfinite(value) or not minimum <= value <= maximum:
        raise ValueError(f"{name} must be finite and in [{minimum}, {maximum}]")


@dataclass(frozen=True)
class RearConfig:
    left_m_per_count: float = 0.0
    right_m_per_count: float = 0.0
    max_wheel_mps: float = 0.0
    # All pin numbers use BCM numbering.
    left_pins: tuple = (12, 5, 6, 17, 27)
    right_pins: tuple = (13, 20, 21, 22, 23)
    left_motor_sign: int = 1
    right_motor_sign: int = 1
    left_ff: float = 0.0
    right_ff: float = 0.0
    kp: float = 0.0
    ki: float = 0.0
    max_duty: float = 0.25

    def __post_init__(self):
        pins = (*self.left_pins, *self.right_pins)
        if len(self.left_pins) != 5 or len(self.right_pins) != 5:
            raise ValueError("each wheel needs EN, IN1, IN2, encoder A, encoder B")
        if any(type(pin) is not int or pin not in range(4, 28) for pin in pins) or len(set(pins)) != 10:
            raise ValueError("rear BCM pins must be unique and within 4..27")
        if self.left_motor_sign not in (-1, 1) or self.right_motor_sign not in (-1, 1):
            raise ValueError("motor signs must be -1 or 1")
        for name in ("left_ff", "right_ff", "kp", "ki"):
            check_number(name, getattr(self, name), 0, 100)
        check_number("max_duty", self.max_duty, 0.01, 1)
        check_number("left_m_per_count", self.left_m_per_count, -0.02, 0.02)
        check_number("right_m_per_count", self.right_m_per_count, -0.02, 0.02)
        check_number("max_wheel_mps", self.max_wheel_mps, 0, 2)
        for scale in (self.left_m_per_count, self.right_m_per_count):
            if scale != 0 and abs(scale) < 1e-7:
                raise ValueError("wheel scale is implausibly small")

    @property
    def scales(self):
        return self.left_m_per_count, self.right_m_per_count


@dataclass(frozen=True)
class SteeringConfig:
    port: str = ""
    device_id: int = 1
    baud: int = 1_000_000
    center_tick: int | None = None
    left_tick: int | None = None
    right_tick: int | None = None

    def __post_init__(self):
        if (not isinstance(self.port, str) or type(self.device_id) is not int or not 0 <= self.device_id <= 252
                or type(self.baud) is not int or self.baud <= 0):
            raise ValueError("invalid steering port, ID or baud")
        ticks = (self.center_tick, self.left_tick, self.right_tick)
        if all(tick is None for tick in ticks):
            return
        if any(type(tick) is not int or not 0 <= tick <= 4095 for tick in ticks):
            raise ValueError("enter all three steering ticks in the same 0..4095 turn")
        center, left, right = ticks
        if not min(left, right) < center < max(left, right):
            raise ValueError("straight tick must fall between left and right limits")
        if max(abs(left - center), abs(right - center)) > 512:
            raise ValueError("steering limits must be within 45 degrees of center")

    @property
    def limits_deg(self):
        if self.center_tick is None:
            raise ValueError("steering calibration is missing")
        return (abs(self.left_tick - self.center_tick) * 360 / 4096,
                abs(self.right_tick - self.center_tick) * 360 / 4096)

    def angle(self, tick):
        sign = 1 if self.left_tick > self.center_tick else -1
        return sign * (tick - self.center_tick) * 360 / 4096

    def target(self, angle):
        left, right = self.limits_deg
        check_number("steer_deg", angle, -right, left)
        direction = 1 if self.left_tick > self.center_tick else -1
        return self.center_tick + round(direction * angle * 4096 / 360)


@dataclass(frozen=True)
class LidarConfig:
    port: str = ""
    forward_deg: float = 0.0
    offset_mm: float = 0.0
    sensor_ahead_m: float = 0.0
    body_width_m: float = 0.0
    front_m: float = 0.0
    rear_m: float = 0.0
    turn_radius_m: float = 0.0
    stop_distance_m: float = 0.0
    acceleration_mps2: float = 0.0
    deceleration_mps2: float = 0.0
    lateral_mps2: float = 0.0
    delay_ms: int = 0

    def __post_init__(self):
        if not isinstance(self.port, str):
            raise ValueError("invalid LiDAR port")
        check_number("LiDAR forward angle", self.forward_deg, -360, 360)
        check_number("LiDAR offset", self.offset_mm, -200, 200)
        for name in ("sensor_ahead_m", "body_width_m", "front_m", "rear_m", "turn_radius_m", "stop_distance_m"):
            check_number(name, getattr(self, name), 0, 10)
        for name in ("acceleration_mps2", "deceleration_mps2", "lateral_mps2"):
            check_number(name, getattr(self, name), 0, 10)
        check_number("LiDAR delay_ms", self.delay_ms, 0, 1000)

    @property
    def geometry_ready(self):
        return bool(self.port and all((self.body_width_m, self.front_m, self.rear_m, self.turn_radius_m,
                                      self.stop_distance_m, self.acceleration_mps2,
                                      self.deceleration_mps2, self.lateral_mps2, self.delay_ms)))


@dataclass(frozen=True)
class IrConfig:
    library: str = ""
    left_curve: tuple = ()
    front_curve: tuple = ()
    right_curve: tuple = ()
    corridor_mm: float = 0.0
    left_offset_mm: float = 0.0
    right_offset_mm: float = 0.0
    stop_front_mm: float = 200.0
    speed_mps: float = 0.08

    def __post_init__(self):
        if not isinstance(self.library, str):
            raise ValueError("IR native library must be a path")
        for name in ("left_curve", "front_curve", "right_curve"):
            curve = tuple(tuple(point) for point in getattr(self, name))
            if curve and len(curve) < 2:
                raise ValueError(f"{name} needs at least two measured points")
            for distance, volts in curve:
                check_number(f"{name} distance", distance, 100, 800)
                check_number(f"{name} voltage", volts, 0.05, 5)
            if any(not (m1 < m2 and v1 > v2) for ((m1, v1), (m2, v2)) in zip(curve, curve[1:])):
                raise ValueError(f"{name} must have ascending distance and descending voltage")
            object.__setattr__(self, name, curve)
        check_number("IR corridor", self.corridor_mm, 0, 1500)
        check_number("IR left offset", self.left_offset_mm, 0, 250)
        check_number("IR right offset", self.right_offset_mm, 0, 250)
        check_number("IR stopping threshold", self.stop_front_mm, 150, 300)
        check_number("IR speed", self.speed_mps, 0.01, 0.10)

    @property
    def ready(self):
        return bool(self.library and self.corridor_mm and self.front_curve and self.left_curve and self.right_curve)


@dataclass(frozen=True)
class VehicleConfig:
    rear: RearConfig = field(default_factory=RearConfig)
    steering: SteeringConfig = field(default_factory=SteeringConfig)
    lidar: LidarConfig = field(default_factory=LidarConfig)
    ir: IrConfig = field(default_factory=IrConfig)
    wheelbase_m: float = 0.0
    rear_track_m: float = 0.0
    max_center_mps: float = 0.15
    commissioned: bool = False
    ir_enabled: bool = False

    def __post_init__(self):
        check_number("wheelbase_m", self.wheelbase_m, 0, 2)
        check_number("rear_track_m", self.rear_track_m, 0, 2)
        check_number("max_center_mps", self.max_center_mps, 0.01, 0.5)
        if type(self.commissioned) is not bool or type(self.ir_enabled) is not bool:
            raise ValueError("commissioned and ir_enabled must be booleans")
        if self.commissioned:
            if not all((self.rear.left_ff, self.rear.right_ff, self.steering.port,
                        self.wheelbase_m, self.rear_track_m, *self.rear.scales,
                        self.rear.max_wheel_mps)) or self.steering.center_tick is None:
                raise ValueError("commissioning requires measured steering, wheels, and explicit ports")
            if self.max_center_mps > self.rear.max_wheel_mps:
                raise ValueError("center speed limit exceeds wheel speed limit")
            angle = math.radians(max(self.steering.limits_deg))
            if self.rear_track_m * math.tan(angle) >= 2 * self.wheelbase_m:
                raise ValueError("measured steering travel exceeds the rear-wheel geometry model")
        ports = [port for port in (self.steering.port, self.lidar.port) if port]
        if len(ports) != len(set(ports)):
            raise ValueError("steering and LiDAR need distinct serial devices")


def load(path):
    with Path(path).open("rb") as stream:
        values = tomllib.load(stream)
    rear = RearConfig(**values.pop("rear", {}))
    steering = SteeringConfig(**values.pop("steering", {}))
    lidar = LidarConfig(**values.pop("lidar", {}))
    ir = IrConfig(**values.pop("ir", {}))
    return VehicleConfig(rear=rear, steering=steering, lidar=lidar, ir=ir, **values)
