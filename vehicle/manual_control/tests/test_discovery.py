import unittest
from unittest.mock import MagicMock, patch

from vehicle.wifi import discovery


class DiscoveryTests(unittest.TestCase):
    def test_uses_windows_interface_when_default_broadcast_fails(self):
        default, ethernet, wifi = [MagicMock() for _ in range(3)]
        for probe in (default, ethernet, wifi):
            probe.__enter__.return_value = probe
        default.sendto.side_effect = OSError("Network unreachable")
        wifi.recvfrom.side_effect = [
            (b"POWERON_NANO 6000", ("192.168.50.223", 5001)),
            (b"POWERON_NANO 5000", ("192.168.50.222", 5001)),
        ]

        with (
            patch.object(discovery.os, "name", "nt"),
            patch.object(discovery, "_windows_broadcasts", return_value=[
                ("172.26.128.1", "172.26.143.255"),
                ("192.168.50.66", "192.168.50.255"),
            ]),
            patch.object(discovery.socket, "socket", side_effect=[default, ethernet, wifi]),
            patch.object(discovery.select, "select", return_value=([wifi], [], [])),
        ):
            self.assertEqual(discovery.discover_host(5000), "192.168.50.222")

        default.bind.assert_called_once_with(("", 0))
        ethernet.bind.assert_called_once_with(("172.26.128.1", 0))
        wifi.bind.assert_called_once_with(("192.168.50.66", 0))
        wifi.sendto.assert_called_once_with(b"POWERON_DISCOVER", ("192.168.50.255", 5001))
        for probe in (default, ethernet, wifi):
            probe.__exit__.assert_called_once()

    def test_default_broadcast_remains_available(self):
        probe = MagicMock()
        probe.__enter__.return_value = probe
        probe.recvfrom.return_value = b"POWERON_NANO 5000", ("192.168.50.222", 5001)

        with (
            patch.object(discovery.os, "name", "posix"),
            patch.object(discovery.socket, "socket", return_value=probe),
            patch.object(discovery.select, "select", return_value=([probe], [], [])),
        ):
            self.assertEqual(discovery.discover_host(5000), "192.168.50.222")

        probe.sendto.assert_called_once_with(b"POWERON_DISCOVER", ("255.255.255.255", 5001))
