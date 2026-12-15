import csv
import os
import matplotlib.pyplot as plt
from firmware.pid_controller import PIDController


def simulate_mode(
    anti_windup: bool,
    setpoint: float = 90.0,
    kp: float = 4.0,
    ki: float = 0.4,
    kd: float = 2.0,
    dt: float = 0.01,
    duration: float = 20.0,
    inertia: float = 1.0,
    damping: float = 2.0,
):
    pid = PIDController(kp=kp, ki=ki, kd=kd, out_min=-100.0, out_max=100.0, anti_windup=anti_windup)
    steps = int(duration / dt)
    position = 0.0
    velocity = 0.0

    times, positions, errors, controls, integrals = [], [], [], [], []

    for step in range(steps):
        t = round(step * dt, 4)
        error = setpoint - position
        control = pid.compute(setpoint=setpoint, measured=position, dt=dt)

        acceleration = (control - damping * velocity) / inertia
        velocity += acceleration * dt
        position += velocity * dt

        times.append(t)
        positions.append(position)
        errors.append(error)
        controls.append(control)
        integrals.append(pid.integral)

    peak_pos = max(positions)
    overshoot = max(0.0, (peak_pos - setpoint) / setpoint * 100.0)
    final_pos = positions[-1]
    final_err = errors[-1]
    max_abs_int = max(abs(x) for x in integrals)

    tol = setpoint * 0.02
    settling_time = None
    for i in range(len(times)):
        if all(abs(p - setpoint) <= tol for p in positions[i:]):
            settling_time = times[i]
            break

    metrics = {
        "final_pos": final_pos,
        "peak_pos": peak_pos,
        "overshoot": overshoot,
        "final_err": final_err,
        "settling_time": settling_time,
        "max_abs_int": max_abs_int,
    }
    return times, positions, errors, controls, integrals, metrics


def run_comparison():
    os.makedirs("results", exist_ok=True)
    os.makedirs("docs/images", exist_ok=True)

    t, pos_base, err_base, ctrl_base, int_base, m_base = simulate_mode(anti_windup=False)
    _, pos_aw, err_aw, ctrl_aw, int_aw, m_aw = simulate_mode(anti_windup=True)

    st_base_str = f"{m_base['settling_time']:.2f} s" if m_base["settling_time"] is not None else "Not reached"
    st_aw_str = f"{m_aw['settling_time']:.2f} s" if m_aw["settling_time"] is not None else "Not reached"

    print("===== PID WITH AND WITHOUT ANTI-WINDUP COMPARISON =====")
    print(f"{'Metric':<25} | {'Baseline':<14} | {'Anti-Windup':<14}")
    print("-" * 59)
    print(f"{'Final position (deg)':<25} | {m_base['final_pos']:<14.4f} | {m_aw['final_pos']:<14.4f}")
    print(f"{'Peak position (deg)':<25} | {m_base['peak_pos']:<14.4f} | {m_aw['peak_pos']:<14.4f}")
    print(f"{'Overshoot (%)':<25} | {m_base['overshoot']:<14.4f} | {m_aw['overshoot']:<14.4f}")
    print(f"{'Final error (deg)':<25} | {m_base['final_err']:<14.4f} | {m_aw['final_err']:<14.4f}")
    print(f"{'Settling time (±2%)':<25} | {st_base_str:<14} | {st_aw_str:<14}")
    print(f"{'Max abs integral':<25} | {m_base['max_abs_int']:<14.4f} | {m_aw['max_abs_int']:<14.4f}")

    if m_base["overshoot"] > 0:
        reduction = (m_base["overshoot"] - m_aw["overshoot"]) / m_base["overshoot"] * 100.0
        print(f"\nOvershoot reduction: {reduction:.2f}%")
    else:
        print("\nOvershoot reduction: N/A (baseline overshoot is zero)")

    with open("results/comparison_metrics.csv", mode="w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["metric", "baseline", "anti_windup"])
        writer.writerow(["final_position_deg", m_base["final_pos"], m_aw["final_pos"]])
        writer.writerow(["peak_position_deg", m_base["peak_pos"], m_aw["peak_pos"]])
        writer.writerow(["overshoot_pct", m_base["overshoot"], m_aw["overshoot"]])
        writer.writerow(["final_error_deg", m_base["final_err"], m_aw["final_err"]])
        writer.writerow(["settling_time_s", st_base_str, st_aw_str])
        writer.writerow(["max_abs_integral", m_base["max_abs_int"], m_aw["max_abs_int"]])

    fig, axs = plt.subplots(2, 2, figsize=(12, 8))
    fig.suptitle("PID Baseline vs Conditional Integration Anti-Windup", fontsize=14, fontweight="bold")

    axs[0, 0].plot(t, pos_base, label="Without Anti-Windup", color="tab:blue")
    axs[0, 0].plot(t, pos_aw, label="With Anti-Windup", color="tab:orange")
    axs[0, 0].axhline(90.0, color="tab:red", linestyle="--", label="Target (90 deg)")
    axs[0, 0].axhspan(88.2, 91.8, color="tab:green", alpha=0.15, label="±2% tolerance")
    axs[0, 0].set_title("Joint Position Response")
    axs[0, 0].set_xlabel("Time (s)")
    axs[0, 0].set_ylabel("Position (deg)")
    axs[0, 0].grid(True, alpha=0.3)
    axs[0, 0].legend()

    axs[0, 1].plot(t, err_base, label="Without Anti-Windup", color="tab:blue")
    axs[0, 1].plot(t, err_aw, label="With Anti-Windup", color="tab:orange")
    axs[0, 1].axhline(0, color="black", linestyle="--", linewidth=1)
    axs[0, 1].set_title("Position Error")
    axs[0, 1].set_xlabel("Time (s)")
    axs[0, 1].set_ylabel("Error (deg)")
    axs[0, 1].grid(True, alpha=0.3)
    axs[0, 1].legend()

    axs[1, 0].plot(t, ctrl_base, label="Without Anti-Windup", color="tab:blue")
    axs[1, 0].plot(t, ctrl_aw, label="With Anti-Windup", color="tab:orange")
    axs[1, 0].axhline(100, color="tab:red", linestyle="--")
    axs[1, 0].axhline(-100, color="tab:red", linestyle="--")
    axs[1, 0].set_title("Control Output")
    axs[1, 0].set_xlabel("Time (s)")
    axs[1, 0].set_ylabel("Control unit")
    axs[1, 0].grid(True, alpha=0.3)
    axs[1, 0].legend()

    axs[1, 1].plot(t, int_base, label="Without Anti-Windup", color="tab:blue")
    axs[1, 1].plot(t, int_aw, label="With Anti-Windup", color="tab:orange")
    axs[1, 1].set_title("Integral Accumulation")
    axs[1, 1].set_xlabel("Time (s)")
    axs[1, 1].set_ylabel("Integral error (deg.s)")
    axs[1, 1].grid(True, alpha=0.3)
    axs[1, 1].legend()

    plt.tight_layout()
    plt.savefig("results/pid_comparison.png", dpi=150)
    plt.savefig("docs/images/pid_comparison.png", dpi=150)
    print("\nGrafik perbandingan tersimpan di docs/images/pid_comparison.png")


if __name__ == "__main__":
    run_comparison()
