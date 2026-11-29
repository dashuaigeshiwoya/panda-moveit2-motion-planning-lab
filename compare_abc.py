
# compare_abc.py
# Compare baseline and quintic blended trajectories.

import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

BASE = Path(__file__).resolve().parent

BASELINE = BASE / "baseline_abc_results" / "baseline_abc.csv"
SMOOTH = BASE / "smooth_abc_results" / "smooth_abc.csv"

OUTPUT = BASE / "comparison_abc_results"

def load_trajectory(path):

    with path.open("r", newline="") as file:
        rows = list(csv.DictReader(file))

    if not rows:
        raise RuntimeError(
            f"Empty trajectory: {path}"
        )

    t = np.array([
        float(row["time_s"])
        for row in rows
    ])

    if np.any(np.diff(t) <= 0):
        raise RuntimeError(
            f"Invalid time axis: {path}"
        )

    names = [
        f"panda_joint{i}"
        for i in range(1, 8)
    ]

    v = np.array([
        [
            float(row[f"{name}_v_rad_s"])
            for name in names
        ]
        for row in rows
    ])

    a = np.array([
        [
            float(row[f"{name}_a_rad_s2"])
            for name in names
        ]
        for row in rows
    ])

    markers = {}

    for row in rows:

        label = row.get("waypoint", "")

        if label in ("B", "C_UP"):
            markers[label] = float(
                row["time_s"]
            )

    return t, v, a, markers

def compare():

    complete = (
        BASE / "baseline_abc_results" / "completed.ok"
    )

    if not complete.exists():
        raise RuntimeError(
            "Baseline A-B-C has not completed successfully."
        )

    tb, vb, ab, mb = load_trajectory(BASELINE)
    ts, vs, ass, ms = load_trajectory(SMOOTH)

    for label, markers in (
        ("Baseline", mb),
        ("Smooth", ms),
    ):
        if not all(
            key in markers
            for key in ("B", "C_UP")
        ):
            raise RuntimeError(
                f"{label} has missing waypoint markers"
            )

    OUTPUT.mkdir(exist_ok=True)

    datasets = [
        ("velocity", vb, vs, "rad/s"),
        ("acceleration", ab, ass, "rad/s^2")
    ]

    for title, original, blended, unit in datasets:

        # At every time sample, select the
        # maximum absolute value among 7 joints.

        original_peak = np.max(
            np.abs(original),
            axis=1
        )

        blended_peak = np.max(
            np.abs(blended),
            axis=1
        )

        plt.figure(figsize=(11, 5))

        plt.plot(
            tb,
            original_peak,
            label="Baseline: independent segments",
            linewidth=2
        )

        plt.plot(
            ts,
            blended_peak,
            label="Smooth: quintic blending",
            linewidth=2
        )

        for point in ("B", "C_UP"):

            plt.axvline(
                mb[point],
                linestyle=":",
                alpha=0.5,
                label=f"Baseline {point}"
            )

            plt.axvline(
                ms[point],
                linestyle="--",
                alpha=0.5,
                label=f"Smooth {point}"
            )

        plt.xlabel("Time (s)")

        plt.ylabel(
            f"Maximum absolute joint {title} ({unit})"
        )

        plt.title(
            f"A-B-C {title.title()} Comparison"
        )

        plt.grid(True)
        plt.legend(fontsize=8)
        plt.tight_layout()

        plt.savefig(
            OUTPUT / f"comparison_{title}.png",
            dpi=160
        )

        plt.close()

    print("\n========== Comparison ==========")

    print(
        f"Baseline duration: {tb[-1]:.3f}s"
    )

    print(
        f"Smooth duration:   {ts[-1]:.3f}s"
    )

    print(
        f"Baseline peak velocity: "
        f"{np.max(np.abs(vb)):.3f} rad/s"
    )

    print(
        f"Smooth peak velocity:   "
        f"{np.max(np.abs(vs)):.3f} rad/s"
    )

    print(
        f"Baseline peak acceleration: "
        f"{np.max(np.abs(ab)):.3f} rad/s^2"
    )

    print(
        f"Smooth peak acceleration:   "
        f"{np.max(np.abs(ass)):.3f} rad/s^2"
    )

    print(
        f"\nResults saved: {OUTPUT}"
    )

if __name__ == "__main__":
    compare()