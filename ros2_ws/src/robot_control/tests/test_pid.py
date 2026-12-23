import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from pid import PIDController


class TestPIDController(unittest.TestCase):
    def test_proportional_only(self):
        pid = PIDController(kp=2.0, ki=0.0, kd=0.0)
        output = pid.compute(setpoint=10.0, measured=6.0, dt=1.0)
        self.assertAlmostEqual(output, 8.0)

    def test_integral_accumulation(self):
        pid = PIDController(kp=0.0, ki=1.0, kd=0.0)
        self.assertAlmostEqual(pid.compute(setpoint=10.0, measured=8.0, dt=0.5), 1.0)
        self.assertAlmostEqual(pid.compute(setpoint=10.0, measured=8.0, dt=0.5), 2.0)

    def test_derivative_response(self):
        pid = PIDController(kp=0.0, ki=0.0, kd=0.5)
        self.assertAlmostEqual(pid.compute(setpoint=10.0, measured=6.0, dt=1.0), 2.0)
        self.assertAlmostEqual(pid.compute(setpoint=10.0, measured=8.0, dt=1.0), -1.0)

    def test_invalid_dt_raises_error(self):
        pid = PIDController(kp=1.0, ki=0.0, kd=0.0)
        with self.assertRaises(ValueError):
            pid.compute(setpoint=10.0, measured=5.0, dt=0.0)

    def test_anti_windup_clamping(self):
        pid = PIDController(kp=0.0, ki=1.0, kd=0.0, integral_limit=5.0)
        # Batas atas
        self.assertAlmostEqual(pid.compute(setpoint=100.0, measured=0.0, dt=1.0), 5.0)
        self.assertAlmostEqual(pid.integral, 5.0)
        # Batas bawah
        self.assertAlmostEqual(pid.compute(setpoint=-100.0, measured=0.0, dt=1.0), -5.0)
        self.assertAlmostEqual(pid.integral, -5.0)

    def test_reset_clears_state(self):
        pid = PIDController(kp=1.0, ki=1.0, kd=1.0)
        pid.compute(setpoint=10.0, measured=5.0, dt=1.0)
        pid.reset()
        self.assertAlmostEqual(pid.integral, 0.0)
        self.assertAlmostEqual(pid.prev_error, 0.0)

    def test_negative_integral_limit_raises_error(self):
        with self.assertRaises(ValueError):
            PIDController(kp=1.0, ki=1.0, kd=0.0, integral_limit=-1.0)


if __name__ == "__main__":
    unittest.main()
