import unittest
from types import SimpleNamespace
from unittest.mock import patch

from vehicle.pi.config import RearConfig, SteeringConfig
from vehicle.pi.devices import Dynamixel, RoboClaw


class SerialFixture:
    def __init__(self, exchanges):
        self.exchanges = iter(exchanges)

    def write(self, packet):
        expected, reply = next(self.exchanges)
        if packet != bytes.fromhex(expected):
            raise AssertionError(f"expected {expected}, sent {packet.hex()}")
        self.reply = bytes.fromhex(reply)
        return len(packet)

    def read(self, size):
        if len(self.reply) > size:
            raise AssertionError("adapter did not request the complete reply")
        return self.reply

    def reset_input_buffer(self):
        pass


class RoboClawTest(unittest.TestCase):
    def test_configuration_selects_uart_baud_and_preserves_usb_default(self):
        for settings in (RearConfig("/dev/ttyACM0"), RearConfig("/dev/serial0", baud=38_400)):
            with self.subTest(port=settings.port), patch("serial.Serial") as serial_port:
                RoboClaw(settings)
                serial_port.assert_called_once_with(settings.port, settings.baud, timeout=0.045,
                                                    write_timeout=0.045, exclusive=True)
        self.assertEqual(RearConfig().baud, 115_200)

    def test_wire_format_and_signed_speed(self):
        link = SerialFixture([("800f", "057bc1"), ("8063", "00032f60"), ("805b", "00205765"),
                              ("8022000000009817", "ff"), ("804e", "fffffffe000000036d86"),
                              ("802500000096ffffff6a95d8", "ff"), ("804e", "fffffffe000000036d86")])
        rear = RoboClaw(RearConfig(), link)
        rear.ready()
        rear.speed(150, -150)
        self.assertEqual(rear.counts(), (2**32 - 2, 3))

    def test_refuses_unknown_configuration_or_corrupted_reply(self):
        valid_timeout = ("800f", "057bc1")
        valid_mode = ("8063", "00032f60")
        for exchanges, error in (
            ([("800f", "057bc0")], "CRC"),
            ([("800f", "002b64")], "timeout"),
            ([valid_timeout, ("8063", "00023f41")], "Packet Serial"),
            ([valid_timeout, valid_mode, ("805b", "00016326")], "quadrature"),
        ):
            with self.subTest(error=error), self.assertRaisesRegex(OSError, error):
                RoboClaw(RearConfig(), SerialFixture(exchanges)).ready()

    def test_probe_only_reads_and_stops_querying_if_output_is_active(self):
        link = SerialFixture([("8030", "00000000d8ce"), ("800f", "057bc1"), ("8063", "00032f60"),
                              ("805b", "00205765"), ("8018", "007bf806"), ("804e", "fffffffe000000036d86")])
        self.assertEqual(RoboClaw(RearConfig(), link).probe(), {
            "serial_timeout_ms": 500, "packet_serial": True, "encoder_modes": [0, 32],
            "bus_v": 12.3, "counts": (2**32 - 2, 3), "output_pwm": (0, 0),
        })
        with self.assertRaisesRegex(OSError, "active output"):
            RoboClaw(RearConfig(), SerialFixture([("8030", "00000001c8ef")])).probe()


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
