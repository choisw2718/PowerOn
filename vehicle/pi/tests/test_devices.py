import unittest
from types import SimpleNamespace
from unittest.mock import patch

from vehicle.pi.config import SteeringConfig
from vehicle.pi.devices import Dynamixel


class DynamixelTest(unittest.TestCase):
    def test_probe_requires_torque_off_and_read_only_calls(self):
        registers = {11: 3, 68: 2, 64: 0, 70: 0, 52: 100, 48: 4000, 132: 1980}
        reads = []

        def read(_port, _id, address):
            reads.append(address)
            return registers[address], 0, 0

        port = SimpleNamespace(setBaudRate=lambda _baud: True, closePort=lambda: None, ser=SimpleNamespace())
        packet = SimpleNamespace(ping=lambda *_: (1030, 0, 0), read1ByteTxRx=read, read4ByteTxRx=read)
        sdk = SimpleNamespace(PortHandler=lambda _: port, PacketHandler=lambda _: packet, COMM_SUCCESS=0)
        steering = Dynamixel(SteeringConfig(), sdk)
        result = steering.probe()
        self.assertEqual(result["position_ticks"], 1980)
        self.assertEqual(result["device_limits_ticks"], (100, 4000))
        self.assertEqual(reads, [11, 68, 64, 70, 52, 48, 132])
        registers[64] = 1
        with self.assertRaisesRegex(OSError, "torque off"):
            steering.probe()
