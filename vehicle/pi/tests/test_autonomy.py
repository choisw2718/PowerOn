from dataclasses import replace
import os
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory
import unittest

from lidar.autopilot.runner import Rotation
from simulation.track.simulator import SCENARIOS, ray_scan, wall_segments
from vehicle.pi.autonomy import Autonomy
from vehicle.pi.config import IrConfig, LidarConfig
from vehicle.pi.controller import VehicleController
from vehicle.pi.ir import IrPath, voltage_to_mm
from vehicle.pi.mock import MockRear, MockSteering, demo_config


class AutonomousDriveTest(unittest.TestCase):
    def test_live_planner_drives_from_a_corridor_and_stops_on_scan_loss(self):
        scenario = SCENARIOS["straight"]
        walls = wall_segments(scenario.outlines)
        lidar = LidarConfig("mock-lidar", sensor_ahead_m=0.066, body_width_m=0.23,
                            front_m=0.15, rear_m=0.15, turn_radius_m=0.4, stop_distance_m=0.30,
                            acceleration_mps2=0.60, deceleration_mps2=0.55, lateral_mps2=0.32,
                            delay_ms=180)
        clock = [100.0]
        events, commands = [], []
        rear, steering = MockRear(lambda: clock[0]), MockSteering()
        control = VehicleController(replace(demo_config(), lidar=lidar), rear, steering,
                                    clock=lambda: clock[0], event=lambda kind, **data: events.append((kind, data)))
        owner = control.claim("lidar")
        control.heartbeat(owner, 0)
        control.step()

        def frames(stop):
            sequence = 0
            for frame in range(8):
                start = clock[0]
                for step in range(4):
                    clock[0] = start + (step + 1) * 0.04
                    sequence += 1
                    control.heartbeat(owner, sequence)
                    if (frame, step) != (0, 3):
                        control.step()
                self.assertFalse(stop.is_set())
                x, y, yaw = control.status()["pose"]
                yield Rotation(start, clock[0], list(ray_scan(walls, x, y + scenario.start_y, yaw, 0.066)))
                control.step()
                commands.append(rear.qpps)
            last_end = clock[0]
            for step in range(14):
                clock[0] = last_end + (step + 1) * 0.04
                control.step()
                if stop.is_set():
                    break
                sequence += 1
                control.heartbeat(owner, sequence)
            self.assertTrue(stop.is_set())

        autonomy = Autonomy(control, lidar_source=frames, sink=lambda kind, **data: events.append((kind, data)))
        autonomy._run(owner)
        reasons = [data["reason"] for event, data in events if event == "autonomy_end"]
        self.assertTrue(any(left > 0 and right < 0 for left, right in commands), (commands, events))
        self.assertTrue(any(kind == "startup_pose_hold" for kind, _ in events))
        self.assertEqual(rear.qpps, (0, 0))
        self.assertFalse(steering.active)
        self.assertEqual(control.status()["stop_reason"], "drive command expired")
        self.assertEqual(reasons, ["LiDAR run ended"])

    def test_native_ir_stops_for_a_close_or_missing_front_return(self):
        compiler = shutil.which("g++")
        if compiler is None:
            self.skipTest("g++ needed for the optional IR native module")
        source = Path(__file__).resolve().parents[1] / "ir_bridge.cpp"
        with TemporaryDirectory() as folder:
            library = Path(folder) / ("poweron-ir.dll" if os.name == "nt" else "poweron-ir.so")
            flags = [] if os.name == "nt" else ["-fPIC"]
            subprocess.run([compiler, "-std=c++11", "-Wall", "-Wextra", "-Werror", "-pedantic",
                            "-shared", *flags, source, "-o", library], check=True)
            self.assertIsNone(voltage_to_mm(0.2, ((100, 2.5), (800, 0.4))))
            self.assertEqual(voltage_to_mm(2.5, ((100, 2.5), (800, 0.4))), 100)
            for blocked in (None, 140):
                path = IrPath(IrConfig(library=str(library), corridor_mm=610), steer_limit=10)
                try:
                    path.update(1.0, (305, 750, 305))
                    duty, steer, _, _, fault = path.update(1.06, (305, 750, 305))
                    self.assertGreater(duty, 0)
                    self.assertAlmostEqual(steer, 0)
                    self.assertIsNone(fault)
                    duty, _, _, _, _ = path.update(1.12, (305, blocked, 305))
                    self.assertEqual(duty, 0)
                finally:
                    path.close()
