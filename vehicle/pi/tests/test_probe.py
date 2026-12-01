import unittest
from unittest.mock import patch

from vehicle.pi.config import VehicleConfig
from vehicle.pi.probe import lidar_info, probe_devices


class ProbeTest(unittest.TestCase):
    def test_empty_config_cannot_claim_that_actuators_are_connected(self):
        with patch("vehicle.pi.probe.L298N", side_effect=OSError("pigpio unavailable")):
            result = probe_devices(VehicleConfig())
        self.assertFalse(result["communications_ok"])
        self.assertEqual({name: check["status"] for name, check in result["checks"].items()},
                         {"rear": "error", "steering": "error", "lidar": "skipped", "ir": "skipped"})

    def test_lidar_reads_device_info_with_motor_disabled(self):
        with patch("serial.Serial") as factory:
            serial = factory.return_value
            serial.write.return_value = 2
            serial.read.side_effect = (bytes.fromhex("a5 5a 14 00 00 00 04"),
                                       bytes((18, 29, 1, 7)) + bytes(16))
            result = lidar_info("device")
        serial.write.assert_called_once_with(b"\xa5\x50")
        serial.close.assert_called_once()
        self.assertIs(serial.dtr, True)
        self.assertEqual(result, {"model_code": 18, "firmware": "1.29", "hardware_revision": 7})
