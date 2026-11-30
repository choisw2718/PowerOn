import unittest

from vehicle.pi.config import RearConfig
from vehicle.pi.devices import RoboClaw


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
