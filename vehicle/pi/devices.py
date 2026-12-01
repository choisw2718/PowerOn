"""Actuator interfaces and the Pi-side USB DYNAMIXEL adapter."""

from contextlib import suppress
from typing import Protocol


class RearDevice(Protocol):
    def ready(self) -> None: ...
    def counts(self) -> tuple[int, int]: ...
    def speed(self, left: int, right: int) -> None: ...
    def stop(self) -> None: ...
    def close(self) -> None: ...


class SteeringDevice(Protocol):
    def position(self) -> int: ...
    def activate(self) -> None: ...
    def move(self, tick: int) -> None: ...
    def release(self) -> None: ...
    def close(self) -> None: ...


class Dynamixel:
    MODEL = 1030
    OPERATING_MODE = 11
    MAX_POSITION = 48
    MIN_POSITION = 52
    TORQUE = 64
    RETURN_LEVEL = 68
    HARDWARE_ERROR = 70
    WATCHDOG = 98
    GOAL_POSITION = 116
    PRESENT_POSITION = 132

    def __init__(self, config, sdk=None):
        if sdk is None:
            import dynamixel_sdk as sdk

        self.config = config
        self.port = sdk.PortHandler(config.port)
        self.packet = sdk.PacketHandler(2.0)
        self.success = sdk.COMM_SUCCESS
        try:
            # PortHandler.setBaudRate opens the SDK port at the requested rate.
            if not self.port.setBaudRate(config.baud):
                raise OSError("could not set the Dynamixel baud rate")
            self.port.ser.write_timeout = 0.045
            model, status, error = self.packet.ping(self.port, config.device_id)
            self._check(status, error)
            if model != self.MODEL:
                raise OSError(f"expected XM430-W210 model {self.MODEL}, received {model}")
        except BaseException:
            if self.port.is_open:
                self.port.closePort()
            raise

    def _check(self, status, error):
        if status != self.success or error:
            raise OSError(f"Dynamixel communication={status}, device error={error}")

    def _read(self, width, address):
        read = self.packet.read1ByteTxRx if width == 1 else self.packet.read4ByteTxRx
        value, status, error = read(self.port, self.config.device_id, address)
        self._check(status, error)
        return value

    def _write(self, width, address, value):
        write = self.packet.write1ByteTxRx if width == 1 else self.packet.write4ByteTxRx
        status, error = write(self.port, self.config.device_id, address, value)
        self._check(status, error)

    def position(self):
        tick = self._read(4, self.PRESENT_POSITION)
        if not 0 <= tick <= 4095:
            raise OSError("Dynamixel position is outside the single-turn range")
        return tick

    def ensure_released(self):
        if self._read(1, self.TORQUE):
            self.release()

    def verify_configuration(self):
        if self._read(1, self.OPERATING_MODE) != 3 or self._read(1, self.RETURN_LEVEL) != 2:
            raise OSError("Dynamixel needs Position Control Mode 3 and Status Return Level 2")
        if self._read(1, self.TORQUE) != 0 or self._read(1, self.HARDWARE_ERROR):
            raise OSError("Dynamixel must start with torque off and no hardware error")
        minimum, maximum = self._read(4, self.MIN_POSITION), self._read(4, self.MAX_POSITION)
        tick = self.position()
        if self.config.center_tick is not None:
            low = min(self.config.left_tick, self.config.right_tick)
            high = max(self.config.left_tick, self.config.right_tick)
            if not minimum <= low < high <= maximum:
                raise OSError("Dynamixel position limits do not cover the measured interval")
            if not low <= tick <= high:
                raise OSError("place the front beam within its measured interval before arming")
        return minimum, maximum, tick

    def probe(self):
        minimum, maximum, tick = self.verify_configuration()
        return {"model_number": self.MODEL, "id": self.config.device_id, "baud": self.config.baud,
                "torque_enabled": False, "position_ticks": tick, "device_limits_ticks": (minimum, maximum)}

    def activate(self):
        if self.config.center_tick is None:
            raise OSError("steering calibration is required before arming")
        _, _, tick = self.verify_configuration()
        try:
            self._write(1, self.WATCHDOG, 0)
            self.move(tick)
            self._write(1, self.WATCHDOG, 25)  # 25 * 20 ms
            if self._read(1, self.WATCHDOG) != 25:
                raise OSError("Dynamixel bus watchdog readback failed")
            self._write(1, self.TORQUE, 1)
        except BaseException:
            with suppress(OSError):
                self.release()
            raise

    def move(self, tick):
        if not 0 <= tick <= 4095:
            raise ValueError("invalid Dynamixel target")
        self._write(4, self.GOAL_POSITION, tick)

    def release(self):
        self._write(1, self.TORQUE, 0)
        if self._read(1, self.TORQUE):
            raise OSError("Dynamixel torque-off readback failed")

    def close(self):
        self.port.closePort()
