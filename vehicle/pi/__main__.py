"""Run the PowerOn Pi service or an offline mock of it."""

import argparse
from contextlib import ExitStack
from dataclasses import asdict
import json
import os
from pathlib import Path
import signal
import threading
import time

from vehicle import drive_data

from .autonomy import Autonomy
from .config import load
from .controller import VehicleController
from .devices import Dynamixel, RoboClaw
from .ir import Ads1115, IrMonitor
from .mock import MockRear, MockSteering, demo_config
from .probe import probe_devices
from .service import make_server


def run_loop(controller, finished):
    next_log = 0.0
    while not finished.is_set():
        start = time.monotonic()
        controller.step()
        if drive_data.recording() and start >= next_log:
            state = controller.status()
            drive_data.event("pi_telemetry", **state)
            next_log = start + 0.10
        finished.wait(max(0, 0.04 - (time.monotonic() - start)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    runtime = parser.add_mutually_exclusive_group(required=True)
    runtime.add_argument("--mock", action="store_true")
    runtime.add_argument("--hardware", action="store_true")
    runtime.add_argument("--probe", action="store_true", help="query configured devices without drive commands")
    parser.add_argument("--config", help="vehicle TOML, required for --hardware and --probe")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--data-dir", type=Path, help="write the session and raw sensor data here")
    args = parser.parse_args()
    if not args.mock and not args.config:
        parser.error("--hardware and --probe require --config")
    try:
        config = demo_config() if args.mock else load(args.config)
    except (OSError, ValueError, TypeError) as error:
        parser.error(str(error))
    backend = "mock" if args.mock else "hardware"
    if args.hardware and not all((config.rear.port, config.steering.port)):
        parser.error("configure the distinct rear and steering serial device paths first")
    if not args.mock:
        paths = [Path(port).resolve() for port in (config.rear.port, config.steering.port, config.lidar.port) if port]
        if len(set(paths)) != len(paths):
            parser.error("rear, steering and LiDAR paths must resolve to separate devices")
    if args.probe:
        report = probe_devices(config)
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return 0 if report["communications_ok"] else 1
    token = os.environ.get("POWERON_PI_TOKEN", "")
    if len(token) < 24 or not token.isascii() or not token.isalnum():
        parser.error("set POWERON_PI_TOKEN to a random ASCII alphanumeric secret of 24+ characters")
    with ExitStack() as cleanup:
        if args.data_dir is not None:
            cleanup.enter_context(drive_data.session(args, "pi-runtime", dict(asdict(config), backend=backend)))
        rear = MockRear() if args.mock else RoboClaw(config.rear)
        cleanup.callback(rear.close)
        rear.stop()
        steering = MockSteering(config.steering.center_tick) if args.mock else Dynamixel(config.steering)
        cleanup.callback(steering.close)
        if args.hardware:
            steering.ensure_released()
        controller = VehicleController(config, rear, steering, event=drive_data.event)
        ir = IrMonitor(Ads1115(), config.ir) if args.hardware and config.ir_enabled else None
        if ir is not None:
            cleanup.callback(ir.close)
        autonomy = Autonomy(controller, ir_monitor=ir, sink=drive_data.event)
        cleanup.callback(autonomy.close)
        finished = threading.Event()

        def terminate(*_):
            finished.set()

        signal.signal(signal.SIGTERM, terminate)
        signal.signal(signal.SIGINT, terminate)
        with make_server(args.port, token, controller, backend=backend,
                         autonomy=autonomy, telemetry=ir.status if ir is not None else dict) as server:
            worker = threading.Thread(target=run_loop, args=(controller, finished), daemon=True)
            worker.start()
            server.timeout = 0.1
            print(f"PowerOn {server.backend} listening on 127.0.0.1:{server.server_port}", flush=True)
            try:
                while not finished.is_set():
                    server.handle_request()
            finally:
                with controller.lock:
                    server.stopping.set()
                    controller.stop("service stopping")
                finished.set()
                worker.join()


if __name__ == "__main__":
    raise SystemExit(main())
