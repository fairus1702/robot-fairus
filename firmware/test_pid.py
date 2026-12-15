from pid_controller import PIDController

def test_pid_proportional_response():
    pid = PIDController(kp=2.0, ki=0.0, kd=0.0)
    assert pid.compute(setpoint=10.0, measured=4.0, dt=0.1) == 12.0

def test_pid_output_saturation():
    pid = PIDController(kp=50.0, ki=0.0, kd=0.0, out_min=-80.0, out_max=80.0)
    assert pid.compute(setpoint=10.0, measured=0.0, dt=0.1) == 80.0
