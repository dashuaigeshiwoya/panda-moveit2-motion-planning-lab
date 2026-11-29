
import csv
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

def analyze_trajectory(trajectory):
    # 1. Read trajectory data
    points = trajectory.points
    names = list(trajectory.joint_names)

    if len(points) < 2 or not names:
        raise ValueError("Trajectory has insufficient data")

    if any(len(p.positions) != len(names) for p in points):
        raise ValueError("Invalid joint position data")

    t = np.array([
        p.time_from_start.sec
        + p.time_from_start.nanosec * 1e-9
        for p in points
    ])

    q = np.array([p.positions for p in points], dtype=float)

    if np.any(np.diff(t) <= 0):
        raise ValueError("Trajectory timestamps must increase")

    # 2. Read velocity and acceleration
    has_velocity = all(
        len(p.velocities) == len(names) for p in points
    )
    has_acceleration = all(
        len(p.accelerations) == len(names) for p in points
    )

    if has_velocity:
        v = np.array([p.velocities for p in points])
    else:
        v = np.gradient(q, t, axis=0)

    if has_acceleration:
        a = np.array([p.accelerations for p in points])
    else:
        a = np.gradient(v, t, axis=0)

    # 3. Calculate performance metrics
    duration = float(t[-1])
    joint_motion = float(np.abs(np.diff(q, axis=0)).sum())
    max_velocity = float(np.max(np.abs(v)))
    max_acceleration = float(np.max(np.abs(a)))

    print("\n===== Trajectory Analysis =====")
    print("Joints:", len(names))
    print("Points:", len(points))
    print(f"Duration: {duration:.3f} s")
    print(f"Total joint motion: {joint_motion:.3f} rad")
    print(f"Max joint velocity: {max_velocity:.3f} rad/s")
    print(f"Max joint acceleration: {max_acceleration:.3f} rad/s^2")
    print("Velocity:", "provided" if has_velocity else "estimated")
    print("Acceleration:", "provided" if has_acceleration else "estimated")

    # 4. Create output folder
    output = Path(__file__).resolve().parent / "trajectory_results"
    output.mkdir(exist_ok=True)

    # 5. Export CSV
    csv_path = output / "trajectory.csv"

    with open(csv_path, "w", newline="") as file:
        writer = csv.writer(file)

        header = ["time_s"]
        for name in names:
            header.extend([
                f"{name}_position_rad",
                f"{name}_velocity_rad_s",
                f"{name}_acceleration_rad_s2"
            ])
        writer.writerow(header)

        for i in range(len(t)):
            row = [float(t[i])]
            for j in range(len(names)):
                row.extend([
                    float(q[i, j]),
                    float(v[i, j]),
                    float(a[i, j])
                ])
            writer.writerow(row)

    # 6. Generate three separate graphs
    datasets = [
        ("position", q, "Position (rad)"),
        ("velocity", v, "Velocity (rad/s)"),
        ("acceleration", a, "Acceleration (rad/s^2)")
    ]

    for filename, data, ylabel in datasets:
        plt.figure(figsize=(10, 5))

        for j, name in enumerate(names):
            plt.plot(t, data[:, j], label=name)

        plt.xlabel("Time (s)")
        plt.ylabel(ylabel)
        plt.title("Panda Joint " + filename.title())
        plt.legend(fontsize=8)
        plt.grid(True)
        plt.tight_layout()
        plt.savefig(output / f"{filename}.png", dpi=150)
        plt.close()

    print("Results saved to:", output)

    return {
        "duration": duration,
        "joint_motion": joint_motion,
        "max_velocity": max_velocity,
        "max_acceleration": max_acceleration
    }