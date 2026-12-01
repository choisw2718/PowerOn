"""Identify the wired devices before granting control to the vehicle service."""

from contextlib import closing
import struct

from .devices import Dynamixel
from .l298n import L298N
from .ir import Ads1115


def lidar_info(port):
    import serial
    from lidar.acquisition.serial_scan import BAUD_RATE

    device = serial.Serial(port=None, baudrate=BAUD_RATE, timeout=0.30,
                           write_timeout=0.30, exclusive=True)
    device.port = port
    device.dtr = True  # DTR asserted stops the A1 accessory board's motor.
    with closing(device):
        device.open()
        device.reset_input_buffer()
        # GET_INFO is a single-response request. No scan or motor start is issued.
        if device.write(b"\xa5\x50") != 2:
            raise OSError("incomplete RPLIDAR information request")
        if device.read(7) != bytes.fromhex("a5 5a 14 00 00 00 04"):
            raise OSError("RPLIDAR information descriptor missing or invalid")
        payload = device.read(20)
        if len(payload) != 20:
            raise OSError("incomplete RPLIDAR information response")
        model, minor, major, hardware, _ = struct.unpack("<BBBB16s", payload)
        return {"model_code": model, "firmware": f"{major}.{minor:02d}", "hardware_revision": hardware}


def probe_devices(config):
    def actuator(make_device, settings):
        with closing(make_device(settings)) as device:
            return device.probe()

    def ir_volts():
        with closing(Ads1115()) as adc:
            return {"sensor_volts": [adc.read(channel) for channel in range(3)]}

    checks = {}
    for name, configured, required, query in (
        ("rear", True, True, lambda: actuator(L298N, config.rear)),
        ("steering", config.steering.port, True, lambda: actuator(Dynamixel, config.steering)),
        ("lidar", config.lidar.port, False, lambda: lidar_info(config.lidar.port)),
        ("ir", config.ir_enabled, False, ir_volts),
    ):
        if not configured:
            checks[name] = {"status": "error" if required else "skipped", "detail": "unconfigured"}
            continue
        try:
            checks[name] = {"status": "ok", **query()}
        except (OSError, ImportError, ValueError) as error:
            checks[name] = {"status": "error", "detail": str(error)}
    return {"communications_ok": all(check["status"] != "error" for check in checks.values()),
            "checks": checks}
