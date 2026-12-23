import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from pid import PIDController


class TestPIDController(unittest.TestCase):
    def test_proportional_only(self):
        pid = PIDController(kp=2.0)
        output = pid.compute(setpoint=10.0, measurement=7.0, dt=0.1)
        self.assertAlmostEqual(output, 6.0)

    def test_pid_terms(self):
        pid = PIDController(kp=1.0, ki=0.5, kd=0.1)
        output = pid.compute(setpoint=10.0, measurement=8.0, dt=0.5)
        self.assertAlmostEqual(output, 2.9)

    def test_reset_clears_state(self):
        pid = PIDController(kp=1.0, ki=1.0, kd=0.5)
        pid.compute(setpoint=5.0, measurement=0.0, dt=1.0)
        pid.reset()
        output = pid.compute(setpoint=0.0, measurement=0.0, dt=1.0)
        self.assertAlmostEqual(output, 0.0)

    def test_invalid_dt_raises(self):
        pid = PIDController(kp=1.0)
        with self.assertRaises(ValueError):
            pid.compute(setpoint=1.0, measurement=0.0, dt=0.0)

    def test_anti_windup_clamps_output_and_integral(self):
        pid = PIDController(
            kp=2.0,
            ki=1.0,
            output_limits=(-5.0, 5.0),
            integral_limits=(-2.0, 2.0),
        )
        out1 = pid.compute(setpoint=10.0, measurement=0.0, dt=1.0)
        self.assertAlmostEqual(out1, 5.0)
        self.assertAlmostEqual(pid._integral, 0.0)

        pid2 = PIDController(kp=0.0, ki=1.0, integral_limits=(-2.0, 2.0))
        out2 = pid2.compute(setpoint=10.0, measurement=0.0, dt=1.0)
        self.assertAlmostEqual(out2, 2.0)
        self.assertAlmostEqual(pid2._integral, 2.0)

    def test_anti_windup_negative_saturation(self):
        pid = PIDController(
            kp=2.0,
            ki=1.0,
            output_limits=(-5.0, 5.0),
            integral_limits=(-2.0, 2.0),
        )
        out = pid.compute(setpoint=0.0, measurement=10.0, dt=1.0)
        self.assertAlmostEqual(out, -5.0)
        self.assertAlmostEqual(pid._integral, 0.0)


if __name__ == "__main__":
    unittest.main()
