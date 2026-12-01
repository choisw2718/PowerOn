from dataclasses import replace
import time
import unittest

from vehicle.pi.l298n import L298N
from vehicle.pi.mock import demo_config
from vehicle.pi.tests.gpio_fixture import VirtualGPIO


class L298NTest(unittest.TestCase):
    def setUp(self):
        self.gpio = VirtualGPIO()
        self.config = replace(demo_config().rear, kp=.3, ki=.4)
        self.driver = L298N(self.config, self.gpio)
        self.addCleanup(self.driver.close)

    def test_pwm_speed_feedback_and_stop(self):
        for _ in range(10):
            time.sleep(.03)
            self.driver.speed(160, -160)
        left, right = self.driver.counts()
        self.assertGreater(left, 0)
        self.assertGreater(right, 2**31)
        self.assertTrue(all(0 < value <= .25 for value in self.driver.duty))
        self.driver.stop()
        self.assertEqual(self.gpio.pwm, {12: 0, 13: 0})
        self.assertTrue(all(self.gpio.read(pin) == 0 for pin in (5, 6, 20, 21)))
        time.sleep(.02)
        self.driver.speed(-120, 120)
        self.assertLess(self.driver.duty[0], 0)
        self.assertEqual((self.gpio.read(5), self.gpio.read(6)), (0, 1))

    def test_deadline_cuts_outputs_and_latches_fault(self):
        time.sleep(.02)
        self.driver.speed(160, -160)
        time.sleep(.2)
        self.assertEqual(self.gpio.pwm, {12: 0, 13: 0})
        with self.assertRaisesRegex(OSError, "deadline"):
            self.driver.ready()

    def test_motor_reversal_and_saturation(self):
        self.driver.config = replace(self.config, left_motor_sign=-1, left_ff=20, ki=10)
        time.sleep(.02)
        self.driver.speed(200, -200)
        self.assertEqual(self.driver.duty[0], .25)
        self.assertEqual(self.driver.integral[0], 0)
        self.assertEqual((self.gpio.read(5), self.gpio.read(6)), (0, 1))

    def test_pin_collisions_and_calibration_required(self):
        with self.assertRaises(ValueError):
            replace(self.config, right_pins=self.config.left_pins)
        time.sleep(.02)
        with self.assertRaises(ValueError):
            self.driver.speed(10000, 10000)
        self.assertEqual(self.gpio.pwm, {12: 0, 13: 0})

    def test_nonfinite_request_stops_existing_motion(self):
        time.sleep(.02)
        self.driver.speed(160, -160)
        with self.assertRaises(ValueError):
            self.driver.speed(float("nan"), -160)
        self.assertEqual(self.gpio.pwm, {12: 0, 13: 0})

    def test_negative_gpio_result_attempts_all_stop_pins(self):
        time.sleep(.02)
        self.driver.speed(160, -160)
        actual = self.gpio.set_PWM_dutycycle

        def fail_left(pin, value):
            return -1 if pin == 12 else actual(pin, value)

        self.gpio.set_PWM_dutycycle = fail_left
        with self.assertRaisesRegex(OSError, "zero output unconfirmed"):
            self.driver.speed(160, -160)
        self.assertEqual(self.gpio.pwm[13], 0)
        self.assertTrue(all(self.gpio.read(pin) == 0 for pin in (5, 6, 20, 21)))
