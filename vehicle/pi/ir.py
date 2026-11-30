"""ADS1115 acquisition and the original IR path controller via a native bridge."""

import ctypes as C
import struct
import threading
import time


def voltage_to_mm(volts, curve):
    """Return only measured-range estimates; near/far signals remain unknown."""
    for (near, high), (far, low) in zip(curve, curve[1:]):
        if low <= volts <= high:
            fraction = (high - volts) / (high - low)
            return 1 / ((1 - fraction) / near + fraction / far)
    return None


class Ads1115:
    address = 0x48

    def __init__(self, bus=None):
        if bus is None:
            from smbus2 import SMBus

            bus = SMBus(1)
        self.bus = bus

    def read(self, channel):
        setting = 0x8000 | ((4 + channel) << 12) | 0x0383
        self.bus.write_i2c_block_data(self.address, 1, list(struct.pack(">H", setting)))
        deadline = time.monotonic() + 0.025
        while not self.bus.read_i2c_block_data(self.address, 1, 2)[0] & 0x80:
            if time.monotonic() >= deadline:
                raise OSError("ADS1115 conversion timeout")
            time.sleep(0.001)
        raw, = struct.unpack(">h", bytes(self.bus.read_i2c_block_data(self.address, 0, 2)))
        # ±4.096 V PGA, with an external 1:2 voltage divider.
        voltage = raw * (4.096 / 32768)
        if not 0 <= voltage <= 2.7:
            raise OSError("ADS1115 input outside the expected divider range")
        return 2 * voltage

    def close(self):
        self.bus.close()


class IrMonitor:
    def __init__(self, adc, config):
        self.adc, self.config = adc, config
        self.stop = threading.Event()
        self.latest = None
        self.error = None
        self.worker = threading.Thread(target=self.read_loop, name="pi-ir", daemon=True)
        self.worker.start()

    def read_loop(self):
        curves = (self.config.left_curve, self.config.front_curve, self.config.right_curve)
        while not self.stop.is_set():
            start = time.monotonic()
            try:
                volts = tuple(self.adc.read(channel) for channel in range(3))
                distances = tuple(voltage_to_mm(value, curve) for value, curve in zip(volts, curves))
                self.latest = (start, volts, distances)
                self.error = None
            except OSError as error:
                self.latest = None
                self.error = str(error)
            self.stop.wait(max(0, 0.06 - (time.monotonic() - start)))

    def status(self):
        return {"ir_sample": self.latest, "ir_error": self.error}

    def close(self):
        self.stop.set()
        self.worker.join()
        self.adc.close()


class IrPath:
    @staticmethod
    def load_library(path):
        library = C.CDLL(path)
        library.poweron_ir_new.argtypes = [C.c_float] * 5
        library.poweron_ir_new.restype = C.c_void_p
        library.poweron_ir_free.argtypes = [C.c_void_p]
        library.poweron_ir_free.restype = None
        library.poweron_ir_update.argtypes = [C.c_void_p, C.c_uint32, C.c_float, C.c_float, C.c_float,
                                              C.POINTER(C.c_float), C.POINTER(C.c_float),
                                              C.POINTER(C.c_bool), C.POINTER(C.c_char_p)]
        library.poweron_ir_update.restype = C.c_char_p
        return library

    def __init__(self, config, steer_limit, library=None):
        self.lib = library if library is not None else self.load_library(config.library)
        self.handle = self.lib.poweron_ir_new(config.corridor_mm, config.left_offset_mm, config.right_offset_mm,
                                               config.stop_front_mm, steer_limit)
        if not self.handle:
            raise MemoryError("could not allocate the IR state machine")

    def update(self, timestamp_s, distances):
        duty, steer, turning, fault = C.c_float(), C.c_float(), C.c_bool(), C.c_char_p()
        state = self.lib.poweron_ir_update(self.handle, int(timestamp_s * 1000),
                                            *(value or 0 for value in distances), C.byref(duty), C.byref(steer),
                                            C.byref(turning), C.byref(fault)).decode()
        return duty.value, steer.value, turning.value, state, fault.value.decode() if fault.value else None

    def close(self):
        self.lib.poweron_ir_free(self.handle)
