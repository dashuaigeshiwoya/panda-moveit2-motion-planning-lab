
# smooth_abc.py
# Independent quintic trajectory blending experiment for Panda
# A (pick) -> B (lift) -> C_UP (transfer) -> C (place)

import csv
import json
import math
import threading
from dataclasses import asdict, dataclass
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene, GetStateValidity
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from mission_data import POINTS, WORK_ORIENTATION
from mission_v3 import execute_step

# ============================================================
# 1. Adjustable experiment parameters
# ============================================================

@dataclass(frozen=True)
class SmoothSettings:
    nominal_speed: float = 0.18
    max_speed: float = 0.30
    max_accel: float = 0.65
    cartesian_step: float = 0.005
    step_dt: float = 0.07
    sample_dt: float = 0.05

PARAM_BOUNDS = {
    "nominal_speed": (0.04, 0.35),
    "max_speed": (0.10, 0.50),
    "max_accel": (0.20, 1.00),
    "cartesian_step": (0.002, 0.012),
    "step_dt": (0.04, 0.20),
    "sample_dt": (0.02, 0.08),
}

def parse_smooth_settings(form):
    """
    Read and validate Dashboard settings.
    Invalid values are rejected before a mission starts.
    """

    values = {}

    for key, (lower, upper) in PARAM_BOUNDS.items():

        try:
            value = float(form[key])

        except (KeyError, TypeError, ValueError):
            raise ValueError(
                f"Invalid or missing parameter: {key}"
            )

        if not math.isfinite(value) or not lower <= value <= upper:
            raise ValueError(
                f"{key} must be in [{lower}, {upper}]"
            )

        values[key] = value

    if values["nominal_speed"] > values["max_speed"]:
        raise ValueError(
            "nominal_speed must be <= max_speed"
        )

    return SmoothSettings(**values)

# ============================================================
# 2. Fixed validation protections
# ============================================================

# These protections are intentionally NOT editable
# through Dashboard.

MAX_JOINT_JUMP = 0.30
MAX_SAMPLE_JUMP = 0.025
JOINT_MARGIN = 0.025

JOINT_LIMITS = [
    (-2.8973, 2.8973),
    (-1.7628, 1.7628),
    (-2.8973, 2.8973),
    (-3.0718, -0.0698),
    (-2.8973, 2.8973),
    (-0.0175, 3.7525),
    (-2.8973, 2.8973),
]

RESULT_DIR = (
    Path(__file__).resolve().parent
    / "smooth_abc_results"
)

# ============================================================
# 3. ROS service helper
# ============================================================

def _ask(node, client, request, timeout=12.0):

    if not client.wait_for_service(timeout_sec=10.0):
        raise RuntimeError(
            f"Service unavailable: {client.srv_name}"
        )

    completed = threading.Event()

    future = client.call_async(request)

    future.add_done_callback(
        lambda _: completed.set()
    )

    if not completed.wait(timeout):
        raise RuntimeError(
            f"Service timed out: {client.srv_name}"
        )

    result = future.result()

    if result is None:
        raise RuntimeError(
            f"Service returned no result: {client.srv_name}"
        )

    return result

# ============================================================
# 4. Read current Panda joint positions
# ============================================================

def _arm_positions(robot):

    state = robot.arm.joint_state

    if state is None:
        raise RuntimeError(
            "No Panda joint state received"
        )

    values = dict(
        zip(state.name, state.position)
    )

    names = robot.arm.joint_names

    if not all(name in values for name in names):
        raise RuntimeError(
            "Incomplete Panda joint state"
        )

    return np.array(
        [values[name] for name in names],
        dtype=float
    )

# ============================================================
# 5. Plan a Cartesian section
# ============================================================

def _section(robot, target, q_start, name, settings):

    trajectory = robot.arm.plan(
        position=POINTS[target],
        quat_xyzw=WORK_ORIENTATION,
        cartesian=True,

        # Adjustable from Dashboard
        cartesian_max_step=settings.cartesian_step,

        cartesian_fraction_threshold=0.999,
        start_joint_state=q_start.tolist(),
        timeout_sec=20.0,
    )

    if trajectory is None or not trajectory.points:
        raise RuntimeError(
            f"Cartesian planning failed: {name}. "
            f"{robot.last_failure()}"
        )

    names = robot.arm.joint_names

    if set(trajectory.joint_names) != set(names):
        raise RuntimeError(
            f"Unexpected joint names: {name}"
        )

    order = [
        trajectory.joint_names.index(n)
        for n in names
    ]

    points = [
        np.array(
            [p.positions[j] for j in order],
            dtype=float
        )
        for p in trajectory.points
    ]

    if np.max(np.abs(points[0] - q_start)) > 0.06:
        raise RuntimeError(
            f"Planning start state mismatch: {name}"
        )

    knots = [q_start.copy()]

    for q in points:

        if not np.all(np.isfinite(q)):
            raise RuntimeError(
                f"Invalid joint values: {name}"
            )

        jump = float(
            np.max(np.abs(q - knots[-1]))
        )

        if jump > MAX_JOINT_JUMP:
            raise RuntimeError(
                f"IK joint jump in {name}: "
                f"{jump:.3f} rad"
            )

        if jump > 1e-6:
            knots.append(q)

    if len(knots) < 2:
        raise RuntimeError(
            f"No movement generated: {name}"
        )

    return knots

# ============================================================
# 6. General quintic polynomial interpolation
# ============================================================

def _quintic_segment(q0, q1, v0, v1, a0, a1, h, u):

    """
    General quintic polynomial.

    Input:
        q0, q1: endpoint joint positions
        v0, v1: endpoint joint velocities
        a0, a1: endpoint joint accelerations
        h: segment duration
        u: normalized time, between 0 and 1

    Output:
        q, v, a
    """

    c0 = q0
    c1 = v0 * h
    c2 = 0.5 * a0 * h * h

    d = q1 - (c0 + c1 + c2)

    e = v1 * h - (c1 + 2.0*c2)

    f = a1 * h*h - 2.0*c2

    c3 = 10*d - 4*e + 0.5*f
    c4 = -15*d + 7*e - f
    c5 = 6*d - 3*e + 0.5*f

    # Position
    q = (
        c0
        + c1*u
        + c2*u**2
        + c3*u**3
        + c4*u**4
        + c5*u**5
    )

    # Velocity
    v = (
        c1
        + 2*c2*u
        + 3*c3*u**2
        + 4*c4*u**3
        + 5*c5*u**4
    ) / h

    # Acceleration
    a = (
        2*c2
        + 6*c3*u
        + 12*c4*u**2
        + 20*c5*u**3
    ) / (h*h)

    return q, v, a

# ============================================================
# 7. Generate continuous blended trajectory
# ============================================================

def _blend(knots, settings):

    positions = np.asarray(
        knots,
        dtype=float
    )

    if len(positions) < 4:
        raise RuntimeError(
            "Not enough path points for blending"
        )

    displacements = np.diff(
        positions,
        axis=0
    )

    # Initial time allocation
    # Both parameters come from Dashboard.

    hs = np.maximum(
        settings.step_dt,

        np.max(
            np.abs(displacements),
            axis=1
        ) / settings.nominal_speed
    )

    knot_times = np.concatenate(
        ([0.0], np.cumsum(hs))
    )

    vel = np.zeros_like(positions)
    acc = np.zeros_like(positions)

    # Shared velocity and acceleration
    # at internal waypoints.

    for i in range(1, len(positions) - 1):

        hp = hs[i - 1]
        hn = hs[i]

        previous_slope = (
            positions[i] - positions[i - 1]
        ) / hp

        next_slope = (
            positions[i + 1] - positions[i]
        ) / hn

        vel[i] = (
            hn * previous_slope
            + hp * next_slope
        ) / (hp + hn)

        acc[i] = (
            2 * (next_slope - previous_slope)
            / (hp + hn)
        )

    all_t = []
    all_q = []
    all_v = []
    all_a = []

    knot_to_sample = {}

    for i, h in enumerate(hs):

        splits = max(
            2,

            # Adjustable from Dashboard
            int(math.ceil(
                h / settings.sample_dt
            )),

            int(math.ceil(
                np.max(
                    np.abs(displacements[i])
                ) / 0.012
            ))
        )

        for j in range(splits + 1):

            if i > 0 and j == 0:
                knot_to_sample[i] = len(all_t) - 1
                continue

            u = j / splits

            q, v, a = _quintic_segment(
                positions[i],
                positions[i + 1],
                vel[i],
                vel[i + 1],
                acc[i],
                acc[i + 1],
                h,
                u
            )

            all_t.append(
                knot_times[i] + u*h
            )

            all_q.append(q)
            all_v.append(v)
            all_a.append(a)

        knot_to_sample[i + 1] = (
            len(all_t) - 1
        )

    t = np.array(all_t)
    q = np.array(all_q)
    v = np.array(all_v)
    a = np.array(all_a)

    if not np.all(np.diff(t) > 0):
        raise RuntimeError(
            "Generated timestamps are not strictly increasing"
        )

    # Apply maximum speed and acceleration limits
    # selected in Dashboard.

    scale = max(
        1.0,

        float(
            np.max(np.abs(v))
        ) / settings.max_speed,

        math.sqrt(
            float(
                np.max(np.abs(a))
            ) / settings.max_accel
        )

    ) * 1.1

    # Slower motion without changing geometric waypoints

    t *= scale
    v /= scale
    a /= scale**2

    return t, q, v, a, knot_to_sample

# ============================================================
# 8. Convert to ROS 2 JointTrajectory
# ============================================================

def _traj(names, t, q, v, a):

    trajectory = JointTrajectory()

    trajectory.joint_names = list(names)

    for i in range(len(t)):

        point = JointTrajectoryPoint()

        point.positions = q[i].tolist()
        point.velocities = v[i].tolist()
        point.accelerations = a[i].tolist()

        nanoseconds = int(
            round(float(t[i]) * 1e9)
        )

        point.time_from_start.sec = (
            nanoseconds // 1_000_000_000
        )

        point.time_from_start.nanosec = (
            nanoseconds % 1_000_000_000
        )

        trajectory.points.append(point)

    return trajectory

# ============================================================
# 9. Save results
# ============================================================

def _save(
    names,
    t,
    q,
    v,
    a,
    b_index,
    cup_index,
    settings
):

    RESULT_DIR.mkdir(exist_ok=True)

    # Save experiment parameters

    with (
        RESULT_DIR / "parameters.json"
    ).open("w", encoding="utf-8") as f:

        json.dump(
            asdict(settings),
            f,
            indent=2
        )

    # Save trajectory CSV

    with (
        RESULT_DIR / "smooth_abc.csv"
    ).open("w", newline="") as f:

        writer = csv.writer(f)

        header = ["time_s", "waypoint"]

        for name in names:
            header.extend([
                f"{name}_q_rad",
                f"{name}_v_rad_s",
                f"{name}_a_rad_s2"
            ])

        writer.writerow(header)

        for i in range(len(t)):

            label = ""

            if i == b_index:
                label = "B"

            elif i == cup_index:
                label = "C_UP"

            row = [float(t[i]), label]

            for j in range(len(names)):

                row.extend([
                    float(q[i, j]),
                    float(v[i, j]),
                    float(a[i, j])
                ])

            writer.writerow(row)

    # Save three plots

    datasets = [
        ("position", q, "rad"),
        ("velocity", v, "rad/s"),
        ("acceleration", a, "rad/s^2")
    ]

    for title, data, unit in datasets:

        plt.figure(figsize=(10, 5))

        for j, name in enumerate(names):

            plt.plot(
                t,
                data[:, j],
                label=name
            )

        plt.axvline(
            t[b_index],
            linestyle="--",
            color="black",
            alpha=0.6,
            label="B"
        )

        plt.axvline(
            t[cup_index],
            linestyle=":",
            color="gray",
            alpha=0.8,
            label="C_UP"
        )

        plt.xlabel("Time (s)")
        plt.ylabel(
            f"{title.title()} ({unit})"
        )

        plt.title(
            "Smooth A-B-C: " + title.title()
        )

        plt.grid(True)
        plt.legend(fontsize=7, ncol=2)
        plt.tight_layout()

        plt.savefig(
            RESULT_DIR / f"{title}.png",
            dpi=150
        )

        plt.close()

# ============================================================
# 10. Validate trajectory
# ============================================================

def _verify(
    robot,
    t,
    q,
    v,
    a,
    b_index,
    cup_index,
    cancelled,
    settings
):

    if not (
        np.isfinite(q).all()
        and np.isfinite(v).all()
        and np.isfinite(a).all()
    ):
        raise RuntimeError(
            "Non-finite trajectory data"
        )

    # Check joint limits

    for j, (lower, upper) in enumerate(JOINT_LIMITS):

        if (
            np.any(q[:, j] <= lower + JOINT_MARGIN)
            or np.any(q[:, j] >= upper - JOINT_MARGIN)
        ):
            raise RuntimeError(
                f"Joint {j + 1} limit violation"
            )

    # Check selected speed and acceleration limits

    if (
        np.max(np.abs(v)) > settings.max_speed + 1e-7
        or np.max(np.abs(a)) > settings.max_accel + 1e-7
    ):
        raise RuntimeError(
            "Velocity or acceleration exceeds selected limit"
        )

    # Check sample density

    if (
        np.max(np.abs(np.diff(q, axis=0)))
        > MAX_SAMPLE_JUMP
    ):
        raise RuntimeError(
            "Sampling too sparse for collision checking"
        )

    node = robot.node

    scene_client = node.create_client(
        GetPlanningScene,
        "/get_planning_scene"
    )

    valid_client = node.create_client(
        GetStateValidity,
        "/check_state_validity"
    )

    scene_request = GetPlanningScene.Request()

    scene_request.components.components = (
        PlanningSceneComponents.ROBOT_STATE
        | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
        | PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
    )

    snapshot = _ask(
        node,
        scene_client,
        scene_request
    ).scene

    # Toy must be attached before blended motion

    attached_objects = (
        snapshot.robot_state.attached_collision_objects
    )

    if not any(
        obj.object.id == "toy_block"
        for obj in attached_objects
    ):
        raise RuntimeError(
            "Toy is not attached in Planning Scene"
        )

    robot_state = snapshot.robot_state
    robot_state.is_diff = False

    names = robot.arm.joint_names
    js_names = list(
        robot_state.joint_state.name
    )

    if not set(names).issubset(js_names):
        raise RuntimeError(
            "Planning Scene joint state incomplete"
        )

    indices = [
        js_names.index(name)
        for name in names
    ]

    old_positions = list(
        robot_state.joint_state.position
    )

    if len(old_positions) != len(js_names):
        raise RuntimeError(
            "Invalid Planning Scene joint state"
        )

    # Collision check every generated sample

    for i in range(len(t)):

        if cancelled():
            raise RuntimeError(
                "Stopped before trajectory execution"
            )

        positions = old_positions.copy()

        for joint, value in zip(indices, q[i]):
            positions[joint] = float(value)

        robot_state.joint_state.position = positions

        request = GetStateValidity.Request()

        request.robot_state = robot_state
        request.group_name = robot.arm.group_name

        response = _ask(
            node,
            valid_client,
            request
        )

        if not response.valid:
            raise RuntimeError(
                "Collision or invalid robot state at "
                f"sample {i}, t={t[i]:.2f}s"
            )

        # Check transfer and vertical movement clearance

        if (
            i % 3 == 0
            or i in (
                b_index,
                cup_index,
                len(t) - 1
            )
        ):

            fk_pose = robot.arm.compute_fk(
                joint_state=q[i].tolist(),
                timeout_sec=6
            )

            if fk_pose is None:
                raise RuntimeError(
                    "FK unavailable: cannot verify clearance"
                )

            p = fk_pose.pose.position

            # Upper transfer section

            if b_index <= i <= cup_index:

                if p.z < 0.525:
                    raise RuntimeError(
                        "Tool dropped below transfer clearance"
                    )

            # Pickup lift

            if i < b_index and p.z < 0.50:

                drift = math.hypot(
                    p.x - POINTS["A"][0],
                    p.y - POINTS["A"][1]
                )

                if drift > 0.04:
                    raise RuntimeError(
                        "Unsafe horizontal drift during lift"
                    )

            # Placement descent

            if i > cup_index and p.z < 0.50:

                drift = math.hypot(
                    p.x - POINTS["C"][0],
                    p.y - POINTS["C"][1]
                )

                if drift > 0.04:
                    raise RuntimeError(
                        "Unsafe horizontal drift during descent"
                    )

    return True

# ============================================================
# 11. Run independent A-B-C experiment
# ============================================================

def run_smooth_abc(
    robot,
    report=lambda step, message: None,
    cancelled=lambda: False,
    settings=None
):

    if settings is None:
        settings = SmoothSettings()

    print(
        "[SMOOTH ABC] Parameters:",
        asdict(settings),
        flush=True
    )

    def step(number, message):

        if cancelled():
            raise RuntimeError(
                "Stopped before next phase"
            )

        report(number, message)

        print(
            f"[SMOOTH ABC] {number}: {message}",
            flush=True
        )

    # Keep original pickup procedure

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
        {"type": "toy", "action": "attach"},
    ]

    for i, item in enumerate(preparation, 1):

        step(
            i,
            f"Original preparation: {item}"
        )

        execute_step(robot, item)

    # Generate three Cartesian sections

    step(
        7,
        "Planning A -> B -> C_UP -> C"
    )

    q_A = _arm_positions(robot)

    knots = [q_A]
    boundaries = {}

    for target in ("B", "C_UP", "C"):

        section = _section(
            robot,
            target,
            knots[-1],
            f"{target} section",
            settings
        )

        knots.extend(section[1:])

        boundaries[target] = (
            len(knots) - 1
        )

        print(
            f"[SMOOTH ABC] Planned {target}, "
            f"path points: {len(knots)}",
            flush=True
        )

    # Quintic blending using selected settings

    t, q, v, a, mapping = _blend(
        knots,
        settings
    )

    b_index = mapping[
        boundaries["B"]
    ]

    cup_index = mapping[
        boundaries["C_UP"]
    ]

    # Intermediate speed should not collapse to zero

    if (
        np.max(np.abs(v[b_index])) < 0.002
        or np.max(np.abs(v[cup_index])) < 0.002
    ):
        raise RuntimeError(
            "Intermediate waypoint speed is near zero"
        )

    print(
        f"[SMOOTH ABC] Samples: {len(t)}",
        flush=True
    )

    print(
        f"[SMOOTH ABC] Duration: {t[-1]:.2f}s",
        flush=True
    )

    print(
        f"[SMOOTH ABC] B speed: "
        f"{np.max(np.abs(v[b_index])):.3f} rad/s",
        flush=True
    )

    print(
        f"[SMOOTH ABC] C_UP speed: "
        f"{np.max(np.abs(v[cup_index])):.3f} rad/s",
        flush=True
    )

    # Validate trajectory

    step(
        8,
        "Checking collisions, clearance and joint limits"
    )

    _verify(
        robot,
        t,
        q,
        v,
        a,
        b_index,
        cup_index,
        cancelled,
        settings
    )

    # Save trajectory and selected parameters

    _save(
        robot.arm.joint_names,
        t,
        q,
        v,
        a,
        b_index,
        cup_index,
        settings
    )

    # Execute the whole connected trajectory

    step(
        9,
        "Executing continuous smooth trajectory"
    )

    current = _arm_positions(robot)

    if np.max(np.abs(current - q[0])) > 0.035:
        raise RuntimeError(
            "Robot moved since planning; execution aborted"
        )

    trajectory = _traj(
        robot.arm.joint_names,
        t,
        q,
        v,
        a
    )

    started = robot.arm.execute(trajectory)

    if not started:
        raise RuntimeError(
            "MoveIt rejected smooth trajectory"
        )

    success = robot.arm.wait_until_executed()

    if not success:
        raise RuntimeError(
            "Smooth trajectory execution failed"
        )

    # Release toy at C

    step(10, "Opening gripper at C")

    execute_step(
        robot,
        {"type": "gripper", "action": "open"}
    )

    step(11, "Placing toy at C")

    execute_step(
        robot,
        {"type": "toy", "action": "place_c"}
    )

    report(
        11,
        "Smooth A-B-C finished; results saved"
    )

    print(
        "[SMOOTH ABC] SUCCESS",
        flush=True
    )