import csv
import os
from firmware.pid_controller import PIDController


def run_simulation(
    setpoint: float = 90.0,
    kp: float = 4.0,
    ki: float = 0.4,
    kd: float = 2.0,
    dt: float = 0.01,
    duration: float = 20.0,
    inertia: float = 1.0,
    damping: float = 2.0,
):
    os.makedirs("results", exist_ok=True)
    pid = PIDController(kp=kp, ki=ki, kd=kd, out_min=-100.0, out_max=100.0)

    steps = int(duration / dt)
    position = 0.0
    velocity = 0.0
    rows = []

    for step in range(steps):
        t = round(step * dt, 4)
        error = setpoint - position
        control = pid.compute(setpoint=setpoint, measured=position, dt=dt)

        # Dinamika joint 1-DOF: J * alpha + B * omega = u
        acceleration = (control - damping * velocity) / inertia
        velocity += acceleration * dt
        position += velocity * dt

        rows.append([t, setpoint, position, error, control, pid.integral])

    csv_path = "results/joint_response_baseline.csv"
    with open(csv_path, mode="w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["time", "setpoint", "position", "error", "control", "integral"])
        writer.writerows(rows)

    peak_pos = max(r[2] for r in rows)
    overshoot = max(0.0, (peak_pos - setpoint) / setpoint * 100.0)

    print("===== SIMULATION RESULTS (BASELINE) =====")
    print(f"Final position : {rows[-1][2]:.4f} deg")
    print(f"Peak position  : {peak_pos:.4f} deg")
    print(f"Final error    : {rows[-1][3]:.4f} deg")
    print(f"Overshoot      : {overshoot:.2f} %")
    print(f"Total samples  : {len(rows)}")
    print(f"Data saved to  : {csv_path}")


if __name__ == "__main__":
    run_simulation()