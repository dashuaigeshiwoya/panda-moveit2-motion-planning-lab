
# baseline_abc.py
# Panda baseline trajectory experiment
#
# A -> B -> C_UP -> C
#
# Three independently planned and executed
# Cartesian segments.
#
# Records commanded joint position, velocity
# and acceleration for comparison with smooth_abc.py.

import csv
import json
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from pymoveit2 import connect

from mission_data import POINTS, WORK_ORIENTATION
from mission_v3 import execute_step
from smooth_abc import SmoothSettings, _arm_positions

BASE_DIR = Path(__file__).resolve().parent

RESULT_DIR = BASE_DIR / "baseline_abc_results"
SMOOTH_RESULT_DIR = BASE_DIR / "smooth_abc_results"

RESULT_DIR.mkdir(exist_ok=True)

COMPLETE_FILE = RESULT_DIR / "completed.ok"

# ------------------------------------------------------------
# 1. Use the same Cartesian step as the smooth experiment
# ------------------------------------------------------------

def read_cartesian_step():

    settings_file = (
        SMOOTH_RESULT_DIR / "parameters.json"
    )

    if settings_file.exists():

        with settings_file.open("r") as file:
            settings = json.load(file)

        value = float(
            settings.get("cartesian_step", 0.005)
        )

    else:
        value = SmoothSettings().cartesian_step

    if not 0.002 <= value <= 0.012:
        raise ValueError(
            "Invalid Cartesian step"
        )

    return value

# ------------------------------------------------------------
# 2. Extract one planned JointTrajectory
# ------------------------------------------------------------

def extract_trajectory(trajectory, joint_names):

    source_names = list(trajectory.joint_names)

    if set(source_names) != set(joint_names):
        raise RuntimeError(
            "Unexpected trajectory joint names"
        )

    order = [
        source_names.index(name)
        for name in joint_names
    ]

    points = trajectory.points

    if len(points) < 2:
        raise RuntimeError(
            "Trajectory has too few points"
        )

    # Time relative to the beginning of this segment

    t = np.array([
        p.time_from_start.sec
        + p.time_from_start.nanosec * 1e-9
        for p in points
    ])

    t = t - t[0]

    if np.any(np.diff(t) <= 0):
        raise RuntimeError(
            "Trajectory timestamps are not increasing"
        )

    # Seven joint positions

    q = np.array([
        [p.positions[j] for j in order]
        for p in points
    ], dtype=float)

    # Use planned velocity if provided

    if all(
        len(p.velocities) == len(source_names)
        for p in points
    ):

        v = np.array([
            [p.velocities[j] for j in order]
            for p in points
        ], dtype=float)

        velocity_source = "provided"

    else:

        v = np.gradient(
            q, t, axis=0
        )

        velocity_source = "estimated"

    # Use planned acceleration if provided

    if all(
        len(p.accelerations) == len(source_names)
        for p in points
    ):

        a = np.array([
            [p.accelerations[j] for j in order]
            for p in points
        ], dtype=float)

        acceleration_source = "provided"

    else:

        a = np.gradient(
            v, t, axis=0
        )

        acceleration_source = "estimated"

    if not (
        np.isfinite(q).all()
        and np.isfinite(v).all()
        and np.isfinite(a).all()
    ):
        raise RuntimeError(
            "Invalid trajectory numerical values"
        )

    print(
        f"[BASELINE] Velocity: {velocity_source}",
        flush=True
    )

    print(
        f"[BASELINE] Acceleration: {acceleration_source}",
        flush=True
    )

    return t, q, v, a

# ------------------------------------------------------------
# 3. Save all segments into one CSV
# ------------------------------------------------------------

def save_results(rows, names, markers):

    csv_path = RESULT_DIR / "baseline_abc.csv"

    with csv_path.open("w", newline="") as file:

        writer = csv.writer(file)

        header = ["time_s", "waypoint"]

        for name in names:

            header += [
                f"{name}_q_rad",
                f"{name}_v_rad_s",
                f"{name}_a_rad_s2"
            ]

        writer.writerow(header)

        for t, label, q, v, a in rows:

            line = [float(t), label]

            for j in range(len(names)):

                line += [
                    float(q[j]),
                    float(v[j]),
                    float(a[j])
                ]

            writer.writerow(line)

    times = np.array(
        [row[0] for row in rows]
    )

    q = np.array(
        [row[2] for row in rows]
    )

    v = np.array(
        [row[3] for row in rows]
    )

    a = np.array(
        [row[4] for row in rows]
    )

    datasets = [
        ("position", q, "rad"),
        ("velocity", v, "rad/s"),
        ("acceleration", a, "rad/s^2")
    ]

    for title, data, unit in datasets:

        plt.figure(figsize=(11, 5))

        for joint, name in enumerate(names):

            plt.plot(
                times,
                data[:, joint],
                label=name
            )

        for label, marker_time in markers.items():

            plt.axvline(
                marker_time,
                linestyle="--",
                alpha=0.65,
                label=label
            )

        plt.xlabel("Elapsed command time (s)")
        plt.ylabel(f"{title.title()} ({unit})")

        plt.title(
            f"Baseline A-B-C: {title.title()}"
        )

        plt.grid(True)
        plt.legend(fontsize=8, ncol=2)
        plt.tight_layout()

        plt.savefig(
            RESULT_DIR / f"{title}.png",
            dpi=150
        )

        plt.close()

    print(
        f"[BASELINE] Results saved: {RESULT_DIR}",
        flush=True
    )

# ------------------------------------------------------------
# 4. Plan and execute three independent sections
# ------------------------------------------------------------

def main():

    # Mark older baseline results as not representing
    # the current run until this run completes.

    COMPLETE_FILE.unlink(missing_ok=True)

    cartesian_step = read_cartesian_step()

    print(
        "[BASELINE] Cartesian step:",
        cartesian_step,
        flush=True
    )

    preparation = [
        {"type": "toy", "action": "add"},
        {"type": "gripper", "action": "open"},
        {"type": "pose", "point": "B"},
        {
            "type": "pose",
            "point": "A",
            "planner": "cartesian"
        },
        {"type": "gripper", "action": "close"},
        {"type": "toy", "action": "attach"}
    ]

    rows = []
    markers = {}

    with connect() as robot:

        # Preparation is the same as Smooth A-B-C.

        for step in preparation:

            print(
                "[BASELINE] Preparation:",
                step,
                flush=True
            )

            execute_step(robot, step)

        arm = robot.arm

        arm.cartesian_avoid_collisions = True

        names = list(arm.joint_names)

        experiment_start = None
        previous_end = 0.0

        for target in ("B", "C_UP", "C"):

            print(
                f"\n[BASELINE] Planning -> {target}",
                flush=True
            )

            # Start each new plan from the current
            # joint state after the previous execution.

            q_start = _arm_positions(robot)

            trajectory = arm.plan(
                position=POINTS[target],
                quat_xyzw=WORK_ORIENTATION,
                cartesian=True,
                cartesian_max_step=cartesian_step,
                cartesian_fraction_threshold=0.999,
                start_joint_state=q_start.tolist(),
                timeout_sec=20.0
            )

            if (
                trajectory is None
                or not trajectory.points
            ):

                raise RuntimeError(
                    f"Planning failed: {target}. "
                    f"{robot.last_failure()}"
                )

            t, q, v, a = extract_trajectory(
                trajectory,
                names
            )

            # Confirm the planned starting joint
            # configuration is close to the robot.

            if np.max(
                np.abs(q[0] - q_start)
            ) > 0.06:

                raise RuntimeError(
                    f"Start mismatch: {target}"
                )

            # Record approximately when the command
            # is submitted, relative to the first
            # movement command.

            issued_at = time.perf_counter()

            if experiment_start is None:
                experiment_start = issued_at

            section_start = (
                issued_at - experiment_start
            )

            section_start = max(
                section_start,
                previous_end + (
                    0.001 if rows else 0.0
                )
            )

            print(
                f"[BASELINE] Executing -> {target}",
                flush=True
            )

            started = arm.execute(trajectory)

            if not started:
                raise RuntimeError(
                    f"Execution rejected: {target}"
                )

            success = arm.wait_until_executed()

            if not success:
                raise RuntimeError(
                    f"Execution failed: {target}"
                )

            # Only record successfully executed
            # trajectory commands.

            for i in range(len(t)):

                label = (
                    target
                    if i == len(t) - 1
                    else ""
                )

                rows.append((
                    section_start + float(t[i]),
                    label,
                    q[i].copy(),
                    v[i].copy(),
                    a[i].copy()
                ))

            previous_end = (
                section_start + float(t[-1])
            )

            markers[target] = previous_end

            print(
                f"[BASELINE] Completed: {target}",
                flush=True
            )

            print(
                f"[BASELINE] Planned duration: "
                f"{t[-1]:.3f}s",
                flush=True
            )

            # Preserve completed segments even if
            # a later segment fails.

            save_results(
                rows,
                names,
                markers
            )

        # Release object at C.

        execute_step(
            robot,
            {
                "type": "gripper",
                "action": "open"
            }
        )

        execute_step(
            robot,
            {
                "type": "toy",
                "action": "place_c"
            }
        )

    COMPLETE_FILE.write_text(
        "Baseline A-B-C completed successfully.\n"
    )

    print(
        "\n[BASELINE] SUCCESS",
        flush=True
    )

    print(
        f"[BASELINE] Total command timeline: "
        f"{previous_end:.3f}s",
        flush=True
    )

if __name__ == "__main__":
    main()