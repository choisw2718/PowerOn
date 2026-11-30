"""Inspect and operate the Pi vehicle through a local SSH tunnel."""

import argparse
from contextlib import contextmanager
import json
import math
import os
import sys
import time

from .client import VehicleClient
from .calibration import measure_rear, measure_steering


@contextmanager
def keyboard():
    if not sys.stdin.isatty():
        raise RuntimeError("interactive mode needs a terminal")
    if os.name == "nt":
        import msvcrt

        yield lambda: msvcrt.getwch() if msvcrt.kbhit() else ""
        return
    import select
    import termios
    import tty

    source = sys.stdin.fileno()
    saved = termios.tcgetattr(source)
    try:
        tty.setcbreak(source)
        yield lambda: os.read(source, 1).decode("ascii", errors="ignore") if select.select([source], [], [], 0)[0] else ""
    finally:
        termios.tcsetattr(source, termios.TCSADRAIN, saved)


def manual(client, speed):
    state = client.status()
    if not 0 < speed <= state["max_center_mps"]:
        raise RuntimeError("manual speed exceeds the Pi's configured limit")
    if not state["commissioned"] or state["steer_limits_deg"] is None:
        raise RuntimeError("the Pi has not been commissioned")
    left, right = state["steer_limits_deg"]
    print("W/S: short forward/reverse · A/D: steer · C: center · Space/X/Q: stop")
    steer = target = deadline = 0.0
    with keyboard() as read_key, client.lease("manual") as lease:
        while True:
            key = read_key().lower()
            now = time.monotonic()
            if key in (" ", "x", "q", "\x03"):
                client.stop()
                break
            if key == "w" or key == "s":
                target, deadline = (speed if key == "w" else -speed), now + 0.18
            elif key == "a":
                steer = min(left, steer + 2)
            elif key == "d":
                steer = max(-right, steer - 2)
            elif key == "c":
                steer = 0.0
            lease.drive(target if now < deadline else 0.0, steer)
            time.sleep(0.075)


def maintain(client, args):
    mode = "manual" if args.command == "pulse" else args.sensor
    end = time.monotonic() + args.seconds
    with client.lease(mode) as lease:
        while time.monotonic() < end:
            if mode == "manual":
                lease.drive(args.speed, args.steer)
            else:
                lease.heartbeat()
            time.sleep(max(0, min(0.09, end - time.monotonic())))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8766, help="local SSH-forwarded TCP port")
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("status")
    sub.add_parser("stop")
    keys = sub.add_parser("manual")
    keys.add_argument("--speed", type=float, default=0.06)
    pulse = sub.add_parser("pulse")
    pulse.add_argument("--speed", type=float, required=True)
    pulse.add_argument("--steer", type=float, default=0.0)
    pulse.add_argument("--seconds", type=float, default=0.25)
    auto = sub.add_parser("auto")
    auto.add_argument("--sensor", choices=("lidar", "ir"), default="lidar")
    auto.add_argument("--seconds", type=float, default=8.0)
    encoders = sub.add_parser("calibrate-rear")
    encoders.add_argument("--distance", type=float, required=True)
    sub.add_parser("calibrate-steering")
    args = parser.parse_args(argv)
    token = os.environ.get("POWERON_PI_TOKEN", "")
    if not token:
        parser.error("set POWERON_PI_TOKEN to the Pi service credential")
    if hasattr(args, "seconds"):
        cap = 1 if args.command == "pulse" else 60
        if not math.isfinite(args.seconds) or not 0 < args.seconds <= cap:
            parser.error(f"seconds must be positive and at most {cap}")
    client = VehicleClient(args.port, token)
    try:
        if args.command == "status":
            print(json.dumps(client.status(), ensure_ascii=False, indent=2))
        elif args.command == "stop":
            client.stop()
        elif args.command == "manual":
            manual(client, args.speed)
        elif args.command == "calibrate-rear":
            measure_rear(client, args.distance)
        elif args.command == "calibrate-steering":
            measure_steering(client)
        else:
            maintain(client, args)
            print(json.dumps(client.status(), ensure_ascii=False, indent=2))
    except (RuntimeError, ValueError) as error:
        parser.exit(1, f"{error}\n")
    except (KeyboardInterrupt, EOFError):
        return 130
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
