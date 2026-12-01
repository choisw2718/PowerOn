"""Pi 4B pigpio PWM and quadrature feedback for the L298N dual bridge."""

from contextlib import suppress
import math
import threading
import time


class L298N:
    def __init__(self, config, gpio=None, *, clock=time.monotonic):
        import pigpio

        self.config, self.clock = config, clock
        self.gpio = gpio if gpio is not None else pigpio.pi("127.0.0.1", 8888)
        self.lock = threading.RLock()
        self.callbacks = []
        self.finished = threading.Event()
        self.fault = None
        self.raw = [0, 0]
        self.states = [0, 0]
        self.integral = [0.0, 0.0]
        self.previous_target = [0.0, 0.0]
        self.duty = [0.0, 0.0]
        self.previous_counts = (0, 0)
        self.previous_time = clock()
        self.deadline = 0.0
        self.pins = (config.left_pins, config.right_pins)
        if not self.gpio.connected:
            self.gpio.stop()
            raise OSError("start local pigpiod on Pi 4B before using L298N")
        try:
            for side, (enable, first, second, a, b) in enumerate(self.pins):
                self.command("set_PWM_dutycycle", enable, 0)
                for pin in (enable, first, second):
                    self.command("set_mode", pin, pigpio.OUTPUT)
                    self.command("write", pin, 0)
                self.command("set_PWM_range", enable, 10000)
                self.command("set_PWM_frequency", enable, 1000)
                for pin in (a, b):
                    self.command("set_mode", pin, pigpio.INPUT)
                    self.command("set_pull_up_down", pin, pigpio.PUD_OFF)
                self.states[side] = (self.command("read", a) << 1) | self.command("read", b)
                for pin in (a, b):
                    self.callbacks.append(self.command("callback",
                        pin, pigpio.EITHER_EDGE,
                        lambda gpio, level, tick, side=side: self.edge(side, gpio, level)))
            self.guard = threading.Thread(target=self.watch, daemon=True, name="l298n-deadline")
            self.guard.start()
        except BaseException:
            self.close()
            raise

    def command(self, name, *args):
        """Normalize pigpio error codes and socket/client errors for the controller."""
        try:
            result = getattr(self.gpio, name)(*args)
            if isinstance(result, int) and result < 0:
                raise OSError(f"pigpio {name} returned {result}")
            return result
        except Exception as error:
            raise OSError(f"pigpio {name}: {error}") from error

    def edge(self, side, pin, level):
        if level not in (0, 1):
            return
        with self.lock:
            old = self.states[side]
            shift = 1 if pin == self.pins[side][3] else 0
            new = (old & ~(1 << shift)) | (level << shift)
            self.states[side] = new
            steps = (0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0)
            self.raw[side] = (self.raw[side] + steps[(old << 2) | new]) % 2**32

    def counts(self):
        with self.lock:
            if self.fault:
                raise OSError(self.fault)
            if not self.gpio.connected:
                raise OSError("pigpio connection lost")
            return tuple(self.raw)

    def ready(self):
        self.counts()
        self.stop()

    def speed(self, left, right):
        with self.lock:
            try:
                if not all(math.isfinite(value) for value in (left, right)):
                    raise ValueError("finite wheel targets required")
                counts = self.counts()
                now = self.clock()
                if self.deadline and now >= self.deadline:
                    self.fault = "L298N control loop deadline expired"
                    raise OSError(self.fault)
                dt = now - self.previous_time
                desired_speeds = tuple(target * scale for target, scale in zip((left, right), self.config.scales))
                if (not all(self.config.scales) or
                        any(abs(value) > self.config.max_wheel_mps + 1e-9 for value in desired_speeds)):
                    raise ValueError("uncalibrated or excessive wheel target")
                if dt <= 0:
                    return
                for side, desired in enumerate(desired_speeds):
                    scale = self.config.scales[side]
                    delta = (counts[side] - self.previous_counts[side] + 2**31) % 2**32 - 2**31
                    measured = delta * scale / dt
                    if desired * self.previous_target[side] <= 0:
                        self.integral[side] = 0.0
                    error = desired - measured
                    feedforward = (self.config.left_ff, self.config.right_ff)[side]
                    candidate = self.integral[side] + error * dt
                    requested = feedforward * desired + self.config.kp * error + self.config.ki * candidate
                    if abs(requested) < self.config.max_duty:
                        self.integral[side] = candidate
                    # Never reverse the bridge to brake a positive target.
                    duty = min(self.config.max_duty, max(0, requested * (1 if desired > 0 else -1)))
                    signed = math.copysign(duty, desired) if desired else 0
                    self.output(side, signed)
                    self.previous_target[side] = desired
                self.previous_counts, self.previous_time = counts, now
                self.deadline = now + 0.15
            except BaseException:
                self.stop()
                raise

    def output(self, side, value):
        enable, first, second, _, _ = self.pins[side]
        sign = (self.config.left_motor_sign, self.config.right_motor_sign)[side]
        self.command("set_PWM_dutycycle", enable, 0)
        self.command("write", first, int(value * sign > 0))
        self.command("write", second, int(value * sign < 0))
        self.command("set_PWM_dutycycle", enable, round(abs(value) * 10000))
        self.duty[side] = value

    def stop(self):
        with self.lock:
            errors = []
            for side, (enable, first, second, _, _) in enumerate(self.pins):
                before = len(errors)
                for name, args in (("set_PWM_dutycycle", (enable, 0)),
                                   ("write", (first, 0)), ("write", (second, 0))):
                    try:
                        self.command(name, *args)
                    except OSError as error:
                        errors.append(str(error))
                if len(errors) == before:
                    self.duty[side] = 0.0
            self.integral = [0.0, 0.0]
            self.previous_target = [0.0, 0.0]
            self.previous_counts, self.previous_time = tuple(self.raw), self.clock()
            self.deadline = 0
            if errors:
                raise OSError("L298N zero output unconfirmed: " + ", ".join(errors))

    def watch(self):
        while not self.finished.wait(0.02):
            with self.lock:
                if self.deadline and self.clock() >= self.deadline:
                    self.fault = "L298N control loop deadline expired"
                    with suppress(OSError):
                        self.stop()

    def probe(self):
        self.stop()
        return {"driver": "L298N", "gpio_commanded_duty": list(self.duty),
                "counts": self.counts(), "pins_bcm": self.pins,
                "verification": "GPIO commands only; external output and wiring require measurement"}

    def close(self):
        self.finished.set()
        guard = getattr(self, "guard", None)
        if guard:
            guard.join(timeout=0.5)
        with suppress(Exception):
            self.stop()
        for callback in self.callbacks:
            callback.cancel()
        self.gpio.stop()
