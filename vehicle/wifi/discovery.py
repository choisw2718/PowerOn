from contextlib import ExitStack
from ipaddress import IPv4Address, IPv4Network
import os
from pathlib import Path
import re
import select
import socket
import time

DISCOVERY_PORT = 5001
DISCOVERY_REQUEST = b"POWERON_DISCOVER"


def configured_ssid() -> str | None:
    sketch = Path(__file__).resolve().parents[1] / "firmware" / "PowerOnNano"
    try:
        header = (sketch / "wifi_secrets.h").read_text(encoding="utf-8")
    except (OSError, UnicodeError):
        return None
    match = re.search(r'^\s*#define\s+WIFI_SSID\s+"([^"]+)"', header, re.MULTILINE)
    return match.group(1) if match else None


def _windows_broadcasts() -> list[tuple[str, str]]:
    import ctypes
    import struct
    from ctypes import wintypes

    get_table = ctypes.WinDLL("iphlpapi").GetIpAddrTable
    get_table.argtypes = (ctypes.c_void_p, ctypes.POINTER(wintypes.DWORD), wintypes.BOOL)
    get_table.restype = wintypes.DWORD
    size = wintypes.DWORD()
    buffer = None
    for _ in range(3):  # The table can grow between the size query and read.
        result = get_table(buffer, ctypes.byref(size), False)
        if result == 0 and buffer is not None:
            break
        if result != 122:  # ERROR_INSUFFICIENT_BUFFER
            return []
        buffer = ctypes.create_string_buffer(size.value)
    else:
        return []

    count, = struct.unpack_from("=I", buffer)
    row = struct.Struct("=4sI4sIIHH")  # MIB_IPADDRROW, including IPv4 address and mask octets.
    routes = []
    for index in range(count):
        address, _, mask, *_ = row.unpack_from(buffer, 4 + index * row.size)
        local = IPv4Address(address)
        if local.is_loopback or local.is_link_local or local.is_unspecified:
            continue
        try:
            network = IPv4Network((local, str(IPv4Address(mask))), strict=False)
        except ValueError:
            continue
        if 0 < network.prefixlen < 31 and local != network.broadcast_address:
            routes.append((str(local), str(network.broadcast_address)))
    return list(dict.fromkeys(routes))


def discover_host(port: int, timeout_seconds: float = 3.0) -> str | None:
    expected = f"POWERON_NANO {port}".encode("ascii")
    deadline = time.monotonic() + timeout_seconds
    routes = [("", "255.255.255.255")]
    if os.name == "nt":
        routes.extend(_windows_broadcasts())

    with ExitStack() as stack:
        probes = {}
        last_error = None
        for local, broadcast in routes:
            try:
                probe = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
                probe.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
                probe.bind((local, 0))
                probe.setblocking(False)
                probes[probe] = broadcast
            except OSError as error:
                last_error = error

        while probes and time.monotonic() < deadline:
            for probe, broadcast in list(probes.items()):
                try:
                    probe.sendto(DISCOVERY_REQUEST, (broadcast, DISCOVERY_PORT))
                except OSError as error:
                    last_error = error
                    del probes[probe]
            until_retry = min(deadline, time.monotonic() + 0.5)
            while probes and (remaining := until_retry - time.monotonic()) > 0:
                readable, _, _ = select.select(list(probes), [], [], remaining)
                if not readable:
                    break
                for probe in readable:
                    try:
                        message, address = probe.recvfrom(64)
                    except BlockingIOError:
                        continue
                    except OSError as error:
                        last_error = error
                        del probes[probe]
                        continue
                    if message.strip() == expected:
                        return address[0]
        if not probes and last_error is not None:
            raise OSError(f"UDP discovery could not run: {last_error}") from last_error
    return None
