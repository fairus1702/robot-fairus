import csv
import os
import matplotlib.pyplot as plt


def plot_baseline(csv_path: str = "results/joint_response_baseline.csv"):
    times, setpoints, positions, errors, controls, integrals = [], [], [], [], [], []

    with open(csv_path, mode="r") as f:
        reader = csv.DictReader(f)
        for row in reader:
            times.append(float(row["time"]))
            setpoints.append(float(row["setpoint"]))
            positions.append(float(row["position"]))
            errors.append(float(row["error"]))
            controls.append(float(row["control"]))
            integrals.append(float(row["integral"]))

    target = setpoints[0]
    tol_low = target * 0.98
    tol_high = target * 1.02

    fig, axs = plt.subplots(2, 2, figsize=(12, 8))
    fig.suptitle("Joint Position Control System - Baseline PID", fontsize=14, fontweight="bold")

    axs[0, 0].plot(times, positions, label="Actual position", color="tab:blue")
    axs[0, 0].axhline(target, color="tab:red", linestyle="--", label=f"Target ({target:.0f} deg)")
    axs[0, 0].axhspan(tol_low, tol_high, color="tab:green", alpha=0.15, label="±2% tolerance")
    axs[0, 0].set_title("Joint Position Response")
    axs[0, 0].set_xlabel("Time (s)")
    axs[0, 0].set_ylabel("Position (deg)")
    axs[0, 0].grid(True, alpha=0.3)
    axs[0, 0].legend()

    axs[0, 1].plot(times, errors, color="tab:purple")
    axs[0, 1].axhline(0, color="black", linestyle="--", linewidth=1)
    axs[0, 1].set_title("Position Error")
    axs[0, 1].set_xlabel("Time (s)")
    axs[0, 1].set_ylabel("Error (deg)")
    axs[0, 1].grid(True, alpha=0.3)

    axs[1, 0].plot(times, controls, label="PID output", color="tab:green")
    axs[1, 0].axhline(100, color="tab:red", linestyle="--", label="Saturation limit")
    axs[1, 0].axhline(-100, color="tab:red", linestyle="--")
    axs[1, 0].set_title("Control Output")
    axs[1, 0].set_xlabel("Time (s)")
    axs[1, 0].set_ylabel("Control unit")
    axs[1, 0].grid(True, alpha=0.3)
    axs[1, 0].legend()

    axs[1, 1].plot(times, integrals, color="tab:orange")
    axs[1, 1].set_title("Integral Accumulation")
    axs[1, 1].set_xlabel("Time (s)")
    axs[1, 1].set_ylabel("Integral error (deg.s)")
    axs[1, 1].grid(True, alpha=0.3)

    plt.tight_layout()
    os.makedirs("docs/images", exist_ok=True)
    plt.savefig("results/pid_baseline_response.png", dpi=150)
    plt.savefig("docs/images/pid_baseline_response.png", dpi=150)
    print("Grafik tersimpan di results/pid_baseline_response.png dan docs/images/pid_baseline_response.png")


if __name__ == "__main__":
    plot_baseline()
