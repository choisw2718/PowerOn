"""Protocol stand-ins connected to the Pi service through pseudo-terminals."""

from binascii import crc_hqx
from contextlib import ExitStack
from math import isfinite
import os
try:
    import pty
except ImportError:  # The acceptance runner reports the POSIX requirement.
    pty = None
import select
import struct
import threading
import time

from simulation.track.simulator import SCENARIOS, ray_scan, wall_segments


def read_exact(fd, size):
    data = bytearray()
    while len(data) < size:
        if not select.select([fd], [], [], 0.25)[0]:
            raise TimeoutError(f"partial frame: {data.hex()} ({size} bytes expected)")
        data.extend(os.read(fd, size - len(data)))
    return bytes(data)


def dxl_crc(data):
    value = 0
    for byte in data:
        value ^= byte << 8
        for _ in range(8):
            value = ((value << 1) ^ (0x8005 if value & 0x8000 else 0)) & 0xffff
    return value.to_bytes(2, "little")


def scan_bytes(drop_front=False):
    scenario = SCENARIOS["straight"]
    rays = list(ray_scan(wall_segments(scenario.outlines), y=scenario.start_y, drop_front=drop_front))[::2]
    return b"".join(struct.pack("<BHH", quality << 2 | (1 if index == 0 else 2),
                               (round(angle * 64) << 1) | 1,
                               round(distance * 4) if isfinite(distance) else 0)
                    for index, (angle, distance, quality) in enumerate(rays))


class VirtualDevices:
    def __init__(self):
        self.finish = threading.Event()
        self.errors = []
        self.resources = ExitStack()
        self.workers = []
        self.rear_output = (0, 0)
        self.positions = (0.0, 0.0)
        self.last_rear = time.monotonic()
        self.rear_packets = []
        self.rear_writes = []
        self.rear_counts_missing = False
        self.steering_writes = []
        self.steering_missing = False
        self.registers = {11: 3, 48: 4095, 52: 0, 64: 0, 68: 2, 70: 0, 98: 0, 116: 2000, 132: 2000}
        self.lidar_mode = "clear"
        self.lidar_packets = []
        self.rotations = {"clear": scan_bytes(), "blind": scan_bytes(drop_front=True)}

    def __enter__(self):
        try:
            self.ports = {name: self.open_terminal(getattr(self, name)) for name in ("rear", "steering", "lidar")}
        except BaseException:
            self.__exit__()
            raise
        return self

    def __exit__(self, *_):
        self.finish.set()
        for worker in self.workers:
            worker.join(0.5)
        self.resources.close()

    def open_terminal(self, device):
        master, slave = pty.openpty()
        self.resources.callback(os.close, master)
        self.resources.callback(os.close, slave)

        def run():
            try:
                device(master)
            except Exception as error:
                if not self.finish.is_set():
                    self.errors.append(f"{device.__name__}: {error}")

        worker = threading.Thread(target=run, daemon=True)
        self.workers.append(worker)
        worker.start()
        return os.ttyname(slave)

    def rear(self, fd):
        fixed = {15: b"\x05", 24: struct.pack(">H", 123), 48: bytes(4),
                 91: bytes(2), 99: b"\x00\x03"}
        while not self.finish.is_set():
            if not select.select([fd], [], [], 0.05)[0]:
                continue
            header = read_exact(fd, 2)
            address, command = header
            if address != 128:
                raise ValueError("incorrect RoboClaw address")
            now = time.monotonic()
            self.positions = tuple(value + rate * (now - self.last_rear)
                                   for value, rate in zip(self.positions, self.rear_output))
            self.last_rear = now
            self.rear_packets.append(command)
            if command in (34, 37):
                layout = ">hh" if command == 34 else ">ii"
                frame = read_exact(fd, struct.calcsize(layout) + 2)
                if crc_hqx(header + frame, 0) != 0:
                    raise ValueError("incorrect RoboClaw CRC")
                self.rear_output = struct.unpack(layout, frame[:-2])
                self.rear_writes.append((command, self.rear_output))
                os.write(fd, b"\xff")
                continue
            if command == 78 and self.rear_counts_missing:
                continue
            data = (struct.pack(">II", *(round(value) % 2**32 for value in self.positions))
                    if command == 78 else fixed[command])
            os.write(fd, data + struct.pack(">H", crc_hqx(header + data, 0)))

    def steering(self, fd):
        while not self.finish.is_set():
            if not select.select([fd], [], [], 0.05)[0]:
                continue
            header = read_exact(fd, 7)
            frame = read_exact(fd, int.from_bytes(header[5:7], "little"))
            if header[:5] != b"\xff\xff\xfd\x00\x01" or dxl_crc(header + frame[:-2]) != frame[-2:]:
                raise ValueError("incorrect Dynamixel header or CRC")
            instruction, parameters = frame[0], frame[1:-2]
            if instruction == 1:
                data = struct.pack("<HB", 1030, 44)
            elif instruction == 2:
                address, width = struct.unpack("<HH", parameters)
                if address == 132 and self.steering_missing:
                    continue
                data = self.registers[address].to_bytes(width, "little")
            elif instruction == 3:
                address = int.from_bytes(parameters[:2], "little")
                value = int.from_bytes(parameters[2:], "little")
                self.registers[address] = value
                self.steering_writes.append((address, value))
                if address == 116:
                    self.registers[132] = value
                data = b""
            else:
                raise ValueError(f"unexpected Dynamixel instruction {instruction}")
            reply = header[:5] + struct.pack("<H", len(data) + 4) + b"\x55\x00" + data
            os.write(fd, reply + dxl_crc(reply))

    def lidar(self, fd):
        active = False
        next_send = 0.0
        index = 0
        scan = self.rotations["clear"]
        while not self.finish.is_set():
            if select.select([fd], [], [], 0.002)[0]:
                request = read_exact(fd, 2)
                self.lidar_packets.append(request)
                if request == b"\xa5\x50":
                    os.write(fd, bytes.fromhex("a55a1400000004") + bytes((18, 29, 1, 7)) + bytes(16))
                elif request == b"\xa5\x20":
                    os.write(fd, bytes.fromhex("a55a0500004081"))
                    active, index, next_send = True, 0, time.monotonic()
                elif request == b"\xa5\x25":
                    active = False
                else:
                    raise ValueError(f"unexpected LiDAR request {request.hex()}")
            now = time.monotonic()
            if not active or self.lidar_mode == "missing" or now < next_send:
                continue
            if index == 0:
                scan = self.rotations[self.lidar_mode]
            end = index + 30
            os.write(fd, scan[index:end])
            index = end % len(scan)
            next_send = max(next_send + 0.0054, now)
