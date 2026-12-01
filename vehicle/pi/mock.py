"""Actuator stand-ins for exercising the complete transport without a Pi."""

from time import monotonic

from .config import RearConfig, SteeringConfig, VehicleConfig


def demo_config():
    return VehicleConfig(
        rear=RearConfig(left_m_per_count=0.0005, right_m_per_count=-0.0005, max_wheel_mps=0.25, left_ff=3, right_ff=3),
        steering=SteeringConfig("mock-steering", center_tick=2000, left_tick=2227, right_tick=1773),
        wheelbase_m=0.14, rear_track_m=0.15, commissioned=True,
    )


class MockRear:
    def __init__(self, clock=monotonic):
        self.clock = clock
        self.previous = clock()
        self.position = [0.0, 0.0]
        self.qpps = (0, 0)

    def counts(self):
        now = self.clock()
        span = now - self.previous
        self.previous = now
        for index, speed in enumerate(self.qpps):
            self.position[index] += speed * span
        return tuple(round(value) % 2**32 for value in self.position)

    def ready(self):
        self.stop()

    def speed(self, left, right):
        self.counts()
        self.qpps = left, right

    def stop(self):
        self.speed(0, 0)

    def close(self):
        self.stop()


class MockSteering:
    def __init__(self, tick=2000):
        self.tick = tick
        self.active = False

    def position(self):
        return self.tick

    def activate(self):
        self.active = True

    def move(self, tick):
        if not self.active:
            raise OSError("mock steering torque is off")
        self.tick = tick

    def release(self):
        self.active = False

    def close(self):
        self.release()
