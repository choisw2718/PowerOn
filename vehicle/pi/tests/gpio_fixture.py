"""Virtual GPIO levels and quadrature edges for the L298N plant."""
import threading
import time


class Callback:
    def __init__(self, fn):
        self.fn = fn

    def cancel(self):
        self.fn = None


class VirtualGPIO:
    connected = True

    def __init__(self):
        self.levels = {}
        self.pwm = {}
        self.callbacks = {}
        self.moves = []
        self.halt = threading.Event()
        self.stalled = False
        self.worker = threading.Thread(target=self.plant, daemon=True)
        self.worker.start()

    def set_mode(self, *_):
        return 0

    def set_pull_up_down(self, *_):
        return 0

    def set_PWM_range(self, *_):
        return 10000

    def set_PWM_frequency(self, *_):
        return 1000

    def set_PWM_dutycycle(self, pin, value):
        self.pwm[pin] = value
        if value:
            self.moves.append((pin, value))

    def write(self, pin, level):
        self.levels[pin] = level

    def read(self, pin):
        return self.levels.get(pin, 0)

    def callback(self, pin, edge, fn):
        item = Callback(fn)
        self.callbacks[pin] = item
        return item

    def plant(self):
        phases = [0, 0]
        fractions = [0.0, 0.0]
        order = (0, 2, 3, 1)
        while not self.halt.wait(.01):
            if self.stalled:
                continue
            for side, (enable, first, second, a, b, scale) in enumerate(
                    ((12, 5, 6, 17, 27, .0005), (13, 20, 21, 22, 23, -.0005))):
                direction = self.read(first) - self.read(second)
                rate = self.pwm.get(enable, 0) / 10000 / 3 * direction / scale
                fractions[side] += abs(rate) * .01
                while fractions[side] >= 1:
                    fractions[side] -= 1
                    previous = order[phases[side]]
                    phases[side] = (phases[side] + (1 if rate > 0 else -1)) % 4
                    current = order[phases[side]]
                    pin = a if previous ^ current == 2 else b
                    level = (current >> (1 if pin == a else 0)) & 1
                    self.levels[pin] = level
                    callback = self.callbacks.get(pin)
                    if callback and callback.fn:
                        callback.fn(pin, level, 0)

    def stop(self):
        self.halt.set()
        self.worker.join(.2)
