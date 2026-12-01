"""Run with python -m vehicle.pi.tests.virtual_acceptance on macOS/Linux."""
from contextlib import closing
from dataclasses import replace
import json
from pathlib import Path
import secrets
import struct
import subprocess
from tempfile import TemporaryDirectory
import threading
import time

from vehicle.pi.controller import VehicleController
from vehicle.pi.autonomy import Autonomy
from vehicle.pi.config import LidarConfig, IrConfig
from vehicle.pi.devices import Dynamixel
from vehicle.pi.ir import Ads1115, IrMonitor
from vehicle.pi.l298n import L298N
from vehicle.pi.mock import MockSteering, demo_config
from vehicle.pi.service import make_server
from vehicle.pi.__main__ import run_loop
from vehicle.pi.tests.gpio_fixture import VirtualGPIO
from vehicle.pi.tests.virtual_devices import VirtualDevices, pty
from vehicle.remote.client import VehicleClient


def wait_for(predicate, timeout=2):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(.01)
    raise AssertionError("expected state did not arrive")


def manual():
    gpio = VirtualGPIO()
    config = replace(demo_config(), rear=replace(demo_config().rear, kp=.3, ki=.4))
    with closing(L298N(config.rear, gpio)) as rear:
        steer = MockSteering()
        control = VehicleController(config, rear, steer)
        finished = threading.Event()
        token = secrets.token_hex(24)
        with make_server(0, token, control, backend="virtual-l298n") as server:
            poll = threading.Thread(target=run_loop, args=(control, finished), daemon=True)
            http = threading.Thread(target=server.serve_forever, daemon=True)
            poll.start()
            http.start()
            client = VehicleClient(server.server_port, token)
            try:
                with client.lease("manual") as lease:
                    lease.drive(.06, 10)
                    wait_for(lambda: gpio.pwm.get(12, 0) > 0 and gpio.pwm.get(13, 0) > 0)
                    assert steer.tick == 2114
                    time.sleep(.10)
                    assert any(control.wheel_mps)
                    wait_for(lambda: not steer.active)
                    assert gpio.pwm == {12: 0, 13: 0}
                    assert client.status()["stop_reason"] == "operator lease expired"
                with client.lease("manual") as lease:
                    lease.drive(-.06, 0)
                    wait_for(lambda: gpio.read(6) == 1 and gpio.read(21) == 1)
                    client.stop()
                    assert gpio.pwm == {12: 0, 13: 0}
                with client.lease("manual") as lease:
                    gpio.stalled = True
                    lease.drive(.06, 0)
                    until = time.monotonic() + 1
                    while not control.fault and time.monotonic() < until:
                        lease.drive(.06, 0)
                        time.sleep(.05)
                    assert "progress" in control.fault
                    assert gpio.pwm == {12: 0, 13: 0}
                    assert not steer.active
                print(json.dumps({"driver": "L298N", "forward_reverse": "passed",
                                  "PC_timeout_stop": "passed", "stall_stop": "passed",
                                  "PWM_off": gpio.pwm}))
            finally:
                control.stop()
                finished.set()
                poll.join(1)
                server.shutdown()
                http.join(1)


class VirtualAdsBus:
    mode = "clear"

    def write_i2c_block_data(self, address, register, data):
        assert (address, register) == (0x48, 1)
        if self.mode == "missing":
            raise OSError("simulated I2C interruption")
        self.channel = ((int.from_bytes(bytes(data), "big") >> 12) & 7) - 4
        assert self.channel in (0, 1, 2)

    def read_i2c_block_data(self, address, register, length):
        assert address == 0x48 and length == 2
        if register == 1:
            return [0x80, 0]
        assert register == 0
        distance = (305, 140 if self.mode == "near" else 750, 305)[self.channel]
        fraction = (1 / distance - 1 / 800) / (1 / 100 - 1 / 800)
        volts = .4 + fraction * 2.2
        return list(struct.pack(">h", round(volts * 4000)))

    def close(self):
        pass


def sensors():
    """Preserve real serial parsers and the native IR controller in GPIO acceptance."""
    if pty is None:
        raise SystemExit("sensor acceptance requires macOS/Linux pseudo-terminals")
    with TemporaryDirectory(prefix="poweron-l298n-sensors-") as scratch, VirtualDevices() as devices:
        library = Path(scratch) / "poweron-ir.so"
        subprocess.run(["c++", "-std=c++11", "-O2", "-shared", "-fPIC",
                        str(Path(__file__).resolve().parents[1] / "ir_bridge.cpp"),
                        "-o", str(library)], check=True)
        config = replace(demo_config(), ir_enabled=True,
                         steering=replace(demo_config().steering, port=devices.ports["steering"], baud=115200),
                         lidar=LidarConfig(port=devices.ports["lidar"], sensor_ahead_m=.066,
                                           body_width_m=.23, front_m=.15, rear_m=.15, turn_radius_m=.4,
                                           stop_distance_m=.3, acceleration_mps2=.6, deceleration_mps2=.55,
                                           lateral_mps2=.32, delay_ms=180),
                         ir=IrConfig(library=str(library), corridor_mm=610,
                                     left_curve=((100, 2.6), (800, .4)),
                                     front_curve=((100, 2.6), (800, .4)),
                                     right_curve=((100, 2.6), (800, .4))))
        bus = VirtualAdsBus()
        gpio = VirtualGPIO()
        with closing(L298N(config.rear, gpio)) as rear, closing(Dynamixel(config.steering)) as steer, \
                closing(IrMonitor(Ads1115(bus), config.ir)) as monitor:
            control = VehicleController(config, rear, steer)
            with closing(Autonomy(control, ir_monitor=monitor)) as autonomy:
                finished = threading.Event()
                token = secrets.token_hex(24)
                with make_server(0, token, control, backend="virtual-sensors", autonomy=autonomy,
                                 telemetry=monitor.status) as server:
                    poll = threading.Thread(target=run_loop, args=(control, finished), daemon=True)
                    http = threading.Thread(target=server.serve_forever, daemon=True)
                    poll.start()
                    http.start()
                    client = VehicleClient(server.server_port, token)

                    def moving():
                        return all(gpio.pwm.get(pin, 0) > 0 for pin in (12, 13))

                    def off():
                        return gpio.pwm == {12: 0, 13: 0}

                    def heartbeat_until(lease, predicate):
                        until = time.monotonic() + 4
                        while time.monotonic() < until:
                            if predicate():
                                return
                            try:
                                lease.heartbeat()
                            except RuntimeError:
                                if predicate():
                                    return
                                raise
                            time.sleep(.05)
                        raise AssertionError(client.status())

                    try:
                        wait_for(lambda: control.sample is not None)
                        for problem in ("missing", "blind"):
                            wait_for(lambda: not autonomy.busy(), 3)
                            with client.lease("lidar") as lease:
                                heartbeat_until(lease, moving)
                                devices.lidar_mode = problem
                                heartbeat_until(lease, off)
                                assert client.status()["stop_reason"] != "operator lease expired"
                                client.stop()
                            devices.lidar_mode = "clear"
                            time.sleep(.2)
                            assert off(), "LiDAR resumed without a new lease"
                        for problem, reason in (("near", "front_too_close"),
                                                ("missing", "sampling unavailable")):
                            wait_for(lambda: not autonomy.busy(), 3)
                            wait_for(lambda: monitor.latest is not None)
                            with client.lease("ir") as lease:
                                heartbeat_until(lease, moving)
                                bus.mode = problem
                                heartbeat_until(lease, lambda: off() and control.owner is None)
                                assert reason in client.status()["stop_reason"], client.status()
                            bus.mode = "clear"
                            time.sleep(.2)
                            assert off(), "IR resumed without a new lease"
                        wait_for(lambda: not autonomy.busy(), 3)
                        with client.lease("manual") as lease:
                            lease.drive(.06, 0)
                            wait_for(moving)
                            devices.steering_missing = True
                            wait_for(lambda: control.fault is not None)
                            assert "Dynamixel" in control.fault and off()
                        assert not devices.errors, devices.errors
                        print(json.dumps({"LiDAR_serial_loss_and_blind_front": "passed",
                                          "IR_native_obstacle_and_I2C_loss": "passed",
                                          "Dynamixel_serial_loss": "passed"}))
                    finally:
                        devices.steering_missing = False
                        control.stop()
                        finished.set()
                        poll.join(1)
                        server.shutdown()
                        http.join(1)


def main():
    manual()
    sensors()


if __name__ == "__main__":
    main()
