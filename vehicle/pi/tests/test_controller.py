from dataclasses import replace
import unittest

from vehicle.pi.config import SteeringConfig, VehicleConfig
from vehicle.pi.controller import VehicleController, count_delta, wheel_targets
from vehicle.pi.mock import MockRear, MockSteering, demo_config


class TestController(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.rear = MockRear(clock=lambda: self.now)
        self.steer = MockSteering()
        self.controller = VehicleController(demo_config(), self.rear, self.steer, clock=lambda: self.now)

    def test_manual_owner_timeout_disarms_and_rejects_old_requests(self):
        owner = self.controller.claim("manual")
        with self.assertRaises(RuntimeError):
            self.controller.claim("manual")
        self.controller.drive(owner, 1, .10, 0)
        with self.assertRaises(ValueError):
            self.controller.drive(owner, 1, .13, 0)
        self.controller.step()
        self.assertEqual(self.rear.qpps, (200, -200))
        self.now = .36
        self.controller.step()
        self.assertEqual(self.rear.qpps, (0, 0))
        self.assertFalse(self.steer.active)
        self.assertEqual(self.controller.status()["stop_reason"], "operator lease expired")
        with self.assertRaises(RuntimeError):
            self.controller.drive(owner, 2, .1, 0)

    def test_sensor_lease_expires_while_operator_heartbeat_is_alive(self):
        config = replace(demo_config(), ir_enabled=True)
        self.controller = VehicleController(config, self.rear, self.steer, clock=lambda: self.now)
        owner = self.controller.claim("ir")
        with self.assertRaisesRegex(RuntimeError, "first operator heartbeat"):
            self.controller.autonomy_drive(owner, .08, 0, 100)
        self.controller.heartbeat(owner, 0)
        self.controller.autonomy_drive(owner, .08, 0, 100)
        self.controller.step()
        self.now = .06
        self.controller.heartbeat(owner, 1)
        self.now = .11
        self.controller.step()
        self.assertEqual(self.controller.status()["stop_reason"], "drive command expired")
        self.assertEqual(self.rear.qpps, (0, 0))

    def test_uncommissioned_and_unmeasured_autonomy_remain_locked(self):
        controller = VehicleController(VehicleConfig(), self.rear, self.steer)
        with self.assertRaisesRegex(RuntimeError, "commissioning"):
            controller.claim("manual")
        with self.assertRaisesRegex(RuntimeError, "LiDAR port"):
            self.controller.claim("lidar")
        self.assertFalse(self.steer.active)

    def test_geometry_reverse_ticks_and_wrap(self):
        config = SteeringConfig(center_tick=2048, left_tick=1840, right_tick=2256)
        left, right = config.limits_deg
        self.assertEqual(config.target(left), 1840)
        self.assertEqual(config.target(-right), 2256)
        self.assertAlmostEqual(config.angle(1840), left)
        self.assertEqual(count_delta(1, 2**32 - 2), 3)
        left_mps, right_mps = wheel_targets(.2, 20, .14, .15, .2)
        self.assertLess(left_mps, right_mps)
        self.assertEqual(right_mps, .2)

    def test_io_failure_stops_and_prevents_further_rear_watchdog_traffic(self):
        owner = self.controller.claim("manual")
        self.controller.drive(owner, 1, .10, 0)
        self.controller.step()
        reads = []

        def unavailable():
            reads.append(1)
            raise OSError("encoder removed")

        self.rear.counts = unavailable
        self.rear.stop = lambda: self.rear.qpps == (0, 0) or self.rear.speed(0, 0)
        self.controller.step()
        self.controller.step()
        self.assertEqual(len(reads), 2)  # one read and mock zero-output attempt
        self.assertIn("encoder removed", self.controller.status()["fault"])
        self.assertFalse(self.steer.active)
