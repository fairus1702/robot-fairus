import unittest
from firmware.pid_controller import PIDController


class TestAntiWindup(unittest.TestCase):
    def test_positive_windup_prevention(self):
        pid = PIDController(kp=2.0, ki=1.0, kd=0.0, out_min=-100.0, out_max=100.0, anti_windup=True)
        for _ in range(10):
            out = pid.compute(setpoint=90.0, measured=0.0, dt=0.1)
        self.assertEqual(out, 100.0)
        self.assertEqual(pid.integral, 0.0)

    def test_negative_windup_prevention(self):
        pid = PIDController(kp=2.0, ki=1.0, kd=0.0, out_min=-100.0, out_max=100.0, anti_windup=True)
        for _ in range(10):
            out = pid.compute(setpoint=0.0, measured=90.0, dt=0.1)
        self.assertEqual(out, -100.0)
        self.assertEqual(pid.integral, 0.0)

    def test_normal_integration_when_not_saturated(self):
        pid = PIDController(kp=1.0, ki=1.0, kd=0.0, out_min=-100.0, out_max=100.0, anti_windup=True)
        pid.compute(setpoint=10.0, measured=0.0, dt=0.5)
        self.assertAlmostEqual(pid.integral, 5.0)

    def test_disabled_anti_windup_accumulates(self):
        pid = PIDController(kp=2.0, ki=1.0, kd=0.0, out_min=-100.0, out_max=100.0, anti_windup=False)
        for _ in range(10):
            pid.compute(setpoint=90.0, measured=0.0, dt=0.1)
        self.assertAlmostEqual(pid.integral, 90.0)


if __name__ == "__main__":
    unittest.main()
