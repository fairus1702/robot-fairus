import unittest
from firmware.pid_controller import PIDController


class TestPIDController(unittest.TestCase):
    def test_proportional_control(self):
        pid = PIDController(kp=2.0, ki=0.0, kd=0.0)
        out = pid.compute(setpoint=50.0, measured=30.0, dt=0.1)
        self.assertAlmostEqual(out, 40.0)

    def test_integral_control(self):
        pid = PIDController(kp=0.0, ki=1.0, kd=0.0)
        pid.compute(setpoint=10.0, measured=0.0, dt=0.5)
        out = pid.compute(setpoint=10.0, measured=0.0, dt=0.5)
        self.assertAlmostEqual(out, 10.0)

    def test_derivative_control(self):
        pid = PIDController(kp=0.0, ki=0.0, kd=0.5)
        pid.compute(setpoint=10.0, measured=0.0, dt=0.1)
        out = pid.compute(setpoint=10.0, measured=5.0, dt=0.1)
        self.assertAlmostEqual(out, -25.0)

    def test_positive_saturation(self):
        pid = PIDController(kp=5.0, ki=0.0, kd=0.0, out_min=-100.0, out_max=100.0)
        out = pid.compute(setpoint=100.0, measured=0.0, dt=0.1)
        self.assertEqual(out, 100.0)

    def test_negative_saturation(self):
        pid = PIDController(kp=5.0, ki=0.0, kd=0.0, out_min=-100.0, out_max=100.0)
        out = pid.compute(setpoint=0.0, measured=100.0, dt=0.1)
        self.assertEqual(out, -100.0)


if __name__ == "__main__":
    unittest.main()
