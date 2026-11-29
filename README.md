# Panda MoveIt 2 Motion Planning Lab

**ROS 2 Humble | MoveIt 2 | Franka Panda | OMPL / RRTConnect | Quintic Polynomial Trajectory Blending | Python | Flask | RViz2**

## 1. Project Overview
Video demonstration:https://youtu.be/5kCDcrhtp_o?si=8TTqRezBSaZg-5FP
This project is a robotic manipulation and motion-planning development platform built around the **Franka Emika Panda 7-DOF robotic arm**, ROS 2 Humble, and MoveIt 2.

It combines a simulated industrial workcell, autonomous pick-and-place task execution, collision-aware motion planning, interactive workspace constraints, trajectory analysis, and custom polynomial trajectory generation.

The project began as a MoveIt 2-based robotic workcell and was progressively extended into a platform for experimenting with motion planning and trajectory generation algorithms.

A key development objective is to understand not only how to use existing motion planners, but also how to analyze their trajectories, develop custom trajectory-generation methods, and integrate those methods with an existing robot execution interface.

**Current implementation environment:** MoveIt 2 Panda demonstration with Fake Hardware and RViz2.

The project has not been validated on a physical Panda robot.

## 2. Key Features

### 2.1 Robotic Workcell Simulation

A simulated robotic workcell is created using MoveIt 2 Planning Scene collision objects.

The environment includes working surfaces, handling stations, trays, and other workspace objects.

The Panda robot performs manipulation tasks within this environment while considering the collision geometry represented in the Planning Scene.

The workcell provides a repeatable environment for testing motion planning, workspace constraints, and manipulation operations.

**Main components:** `workcell_scene.py`, `toy_scene.py`

### 2.2 Automated Pick-and-Place Workflow

The project includes an automated, multi-stage object handling workflow.

The primary Full Workflow contains **27 task steps**, combining robot motion commands, gripper operations, and virtual object management.

The workflow includes:

- Approaching an incoming object
- Cartesian descent to the pickup position
- Closing the gripper and attaching the virtual object
- Lifting the object from its initial location
- Transferring the object to a designated tray
- Releasing the object
- Simulating an inspection-related station transfer
- Picking up the transferred object
- Moving through additional handling locations
- Placing the object at the final packing station
- Returning the robot to its home configuration

The inspection-related transfer is represented by a simulated task operation; this project does not implement an automatic visual inspection algorithm.

The task execution system separates high-level mission definitions from low-level robot movement commands.

**Main components:** `mission_data.py`, `mission_v3.py`, `motion_control.py`

### 2.3 RRTConnect Motion Planning

The robot uses MoveIt 2 and the OMPL planning framework for collision-aware motion planning.

RRTConnect is used for pose-based planning requests.

The planner searches the robot's configuration space for a feasible path between the current configuration and the target configuration.

The project demonstrates:

- Joint-space motion planning
- Pose-target motion requests
- Collision checking against the Planning Scene
- Planning retries when required
- Motion execution through the robot trajectory interface
- The influence of workspace obstacles on planned robot motion

RRTConnect is an existing OMPL planning algorithm used through MoveIt 2. This project integrates and experiments with the planner rather than implementing RRTConnect from scratch.

### 2.4 Cartesian Motion Planning

Selected manipulation operations use Cartesian motion planning.

Examples include:

- Vertically approaching an object
- Lifting an object after grasping
- Lowering an object to a tray
- Retracting from a placement location

Cartesian planning is useful when the end-effector should approximately follow a specified geometric path, such as a vertical pickup or placement movement.

The project combines Cartesian planning with general-purpose pose planning to support different manipulation requirements.

### 2.5 Adjustable Workspace Constraints

The project introduces virtual walls and workspace boundaries around the Panda robot.

These constraints are represented as collision geometry in MoveIt 2.

Available configurations include:

- **Normal:** Standard constrained workspace
- **Tight:** More restrictive workspace
- **Custom:** User-defined workspace boundaries
- **Remove:** Remove previously added boundaries

The boundary configuration can be changed during testing while the robot is stationary.

This experiment demonstrates how collision constraints influence the paths selected by a sampling-based motion planner.

In testing, restricting the available workspace helped reduce some undesirable large robot movements.

This is an observed behavior of the tested configurations, not a guarantee of optimal or minimum-distance motion.

**Main component:** `workspace_walls.py`

### 2.6 Web-Based Robot Mission Control

A browser-based dashboard is implemented using Flask.

The dashboard provides an interface for controlling the Panda workcell without manually invoking each mission through a terminal.

Supported functions include:

- Mission selection
- Starting the Full Workflow
- Running individual task modes
- Displaying mission status and execution progress
- Requesting a stop between execution phases
- Recording execution events
- Launching an independent trajectory blending experiment
- Adjusting trajectory generation parameters

The original mission workflow and the trajectory blending experiment are maintained as separate execution modes.

**Main component:** `dashboard.py`

### 2.7 Robot Trajectory Data Analysis

A trajectory analysis module was added to inspect motion trajectories generated by MoveIt 2.

For each analyzed trajectory, the module reads the Panda's seven joint trajectories.

The data includes:

- Joint positions
- Joint velocities
- Joint accelerations
- Time from trajectory start

The analyzer calculates motion-related metrics such as trajectory duration, accumulated joint displacement, and peak joint velocity and acceleration.

The results can be exported for further analysis and visualization.

Generated outputs include:

- `trajectory.csv`
- `position.png`
- `velocity.png`
- `acceleration.png`

This module provides a way to inspect the motion planned by MoveIt 2 instead of evaluating robot movement only through visual observation.

**Main component:** `trajectory_analyzer.py`

**Note:** The analyzer processes the trajectory supplied to it. In the current integration, individual planned motion segments may be analyzed separately, and the most recent output can overwrite a previous result. The output is not necessarily a recording of the entire Full Workflow.

### 2.8 Cubic and Quintic Polynomial Interpolation

A separate trajectory-generation experiment compares cubic and quintic polynomial interpolation.

The module uses the starting and ending joint configurations from a previously recorded trajectory and generates new interpolated trajectories.

**Cubic polynomial interpolation**

The cubic method generates a position trajectory satisfying specified endpoint position and velocity conditions.

In the current comparison, the initial and final velocities are set to zero.

**Quintic polynomial interpolation**

The quintic method uses position, velocity, and acceleration boundary conditions.

In the standalone comparison, initial and final velocities and accelerations are set to zero.

This provides a controlled comparison of:

- Joint position profiles
- Joint velocity profiles
- Joint acceleration profiles
- Endpoint motion behavior
- Differences between cubic and quintic trajectories

The standalone polynomial experiment exports trajectory data and comparison plots.

**Main component:** `polynomial_trajectory.py`

These standalone interpolation experiments do not automatically preserve the collision-free path of the original MoveIt 2 trajectory and are not used directly as executable collision-validated robot motions.

### 2.9 Quintic Polynomial Trajectory Blending

The most recent development introduces an independent trajectory blending experiment.

**Objective:** Improve continuity between consecutive robot movement segments while preserving the original pick-and-place workflow.

The experiment uses the following sequence:

**A (grasp) → B (lift) → C_UP (safe transfer) → C (place)**

The robot first approaches point A and grasps the virtual object using the existing task-execution functions.

After the object has been attached, the system prepares the A-to-C movement through the intermediate points B and C_UP.

Instead of executing every movement section as a separate stop-and-start operation, the experiment constructs a single joint trajectory.

The trajectory is generated using general quintic polynomial interpolation.

At internal trajectory points, adjacent polynomial segments share velocity and acceleration boundary values.

This provides continuous joint position, velocity, and acceleration profiles between the generated polynomial segments.

The algorithm allows nonzero velocity at intermediate points, so the arm does not have to be explicitly commanded to stop at every intermediate waypoint.

**Important distinction:** The geometric path is initially obtained through MoveIt 2 planning. The custom algorithm generates the joint trajectory and its timing. Quintic interpolation itself is not a replacement for collision-aware geometric path planning.

#### Algorithm Pipeline

1. Execute the existing grasp preparation sequence.
2. Obtain the current Panda joint configuration.
3. Plan Cartesian path sections toward B, C_UP, and C.
4. Collect joint-space waypoints.
5. Estimate segment durations and internal waypoint derivatives.
6. Generate quintic polynomial segments using shared boundary conditions.
7. Apply trajectory time scaling based on selected velocity and acceleration limits.
8. Validate the generated trajectory against motion and sampled collision constraints.
9. Submit the resulting `JointTrajectory` through the existing MoveIt 2 execution interface.
10. Stop at C and release the object.

The original Full Workflow is preserved as a separate mode.

**Main component:** `smooth_abc.py`

### 2.10 Interactive Trajectory Parameter Adjustment

The Flask dashboard includes adjustable parameters for the Smooth A-B-C experiment.

| Parameter | Default | Purpose |
|---|---:|---|
| Nominal Speed | 0.18 rad/s | Influences initial trajectory timing |
| Maximum Joint Speed | 0.30 rad/s | Sets the selected maximum joint velocity |
| Maximum Joint Acceleration | 0.65 rad/s² | Sets the selected maximum joint acceleration |
| Cartesian Planning Step | 0.005 m | Controls Cartesian path discretization |
| Minimum Segment Time | 0.07 s | Sets a minimum initial time for each interpolation segment |
| Trajectory Sample Interval | 0.05 s | Controls the trajectory sampling resolution |

The dashboard validates parameter inputs before starting the experiment.

The selected settings affect the custom trajectory generation process and are not intended to change the original Full Workflow.

The values above are experimental settings rather than the rated physical limits of the Panda robot.

## 3. Quintic Polynomial Formulation

For a single joint and a trajectory segment of duration \(T\), the general quintic polynomial can be expressed in normalized time:

\[
q(s) = c_0 + c_1s + c_2s^2 + c_3s^3 + c_4s^4 + c_5s^5
\]

where:

\[
s = \frac{t}{T}, \qquad 0 \leq s \leq 1
\]

The six coefficients are determined by six boundary conditions:

- Initial position
- Final position
- Initial velocity
- Final velocity
- Initial acceleration
- Final acceleration

The trajectory velocity and acceleration are obtained by differentiating the position polynomial with respect to time.

For trajectory blending, internal waypoint velocities and accelerations are shared by adjacent polynomial segments.

This allows consecutive segments to satisfy continuity conditions for position, velocity, and acceleration.

Increasing the trajectory duration can reduce velocity and acceleration magnitudes without changing the sampled joint positions.

The implemented method does not explicitly enforce a jerk limit or guarantee a globally optimal trajectory.

## 4. Trajectory Validation

Before executing the custom Smooth A-B-C trajectory, the experiment performs several checks.

These include:

- Finite numerical trajectory values
- Joint position limits
- Selected joint velocity limits
- Selected joint acceleration limits
- Joint-space sampling density
- Attached-object state
- Sampled robot-state collision validity
- Selected tool-height and horizontal-drift constraints
- Consistency between the planned start state and the current joint state

The custom trajectory is not submitted for execution if the validation process fails.

Collision validity is evaluated at sampled robot configurations. Consequently, the checks do not constitute a mathematical guarantee of continuous collision-free motion between every pair of samples.

Because interpolation occurs in joint space, the end-effector may deviate from the exact Cartesian geometry between the original waypoints. Additional validation is important during pickup, transfer, and placement.

This is a simulation-oriented research and learning project, not a certified physical robot safety system.

## 5. Software Architecture

The project separates task definition, motion control, planning-scene management, custom trajectory algorithms, and the user interface.

| File | Responsibility |
|---|---|
| `dashboard.py` | Flask-based mission control, experiment selection, parameter configuration, and execution status |
| `mission_data.py` | Workpoint positions, joint targets, and mission step definitions |
| `mission_v3.py` | High-level task execution and mission management |
| `motion_control.py` | Pose, Cartesian, joint, gripper, and MoveIt 2 motion control |
| `workcell_scene.py` | Workcell geometry and planning-scene objects |
| `workspace_walls.py` | Normal, tight, and custom virtual workspace boundaries |
| `toy_scene.py` | Virtual object creation, attachment, detachment, transfer, and placement |
| `trajectory_analyzer.py` | Joint-trajectory data extraction, metrics, CSV export, and plotting |
| `polynomial_trajectory.py` | Standalone cubic/quintic interpolation and trajectory comparison |
| `smooth_abc.py` | Multi-section quintic trajectory blending, validation, execution, and results export |

The system uses the open-source `pymoveit2` library as an interface to MoveIt 2.

The custom Python modules operate at the application and trajectory-generation layers. ROS 2, MoveIt 2, OMPL, and the Panda demonstration configuration provide the underlying robotics framework.

## 6. Development Environment

The current development environment consists of:

- Ubuntu 22.04
- ROS 2 Humble
- MoveIt 2
- Franka Panda 7-DOF robot model
- RViz2
- Python 3
- NumPy
- Matplotlib
- Flask
- `pymoveit2`
- MoveIt 2 Panda demonstration using Fake Hardware

No Gazebo physics simulation is required for the current setup.

Physical Panda deployment has not been tested.

## 7. Running the Project

The following instructions assume ROS 2 Humble, MoveIt 2, the Panda demonstration configuration, and Python dependencies are installed.

The custom project scripts are placed in the ROS 2 workspace root, alongside the `src` directory, following the layout used during development.

### Terminal 1 — Start Panda, MoveIt 2 and RViz2

Run these commands:

`cd ~/moveit2_learning_ws`

`unset GTK_PATH`

`source /opt/ros/humble/setup.bash`

`source ~/moveit2_learning_ws/install/setup.bash`

`ros2 launch moveit_resources_panda_moveit_config demo.launch.py`

### Terminal 2 — Create the Workcell

Run:

`cd ~/moveit2_learning_ws`

`source /opt/ros/humble/setup.bash`

`source install/setup.bash`

`python3 workcell_scene.py add`

`python3 workspace_walls.py normal`

Optional workspace modes:

- `python3 workspace_walls.py tight`
- `python3 workspace_walls.py remove`

Custom workspace boundaries are also supported by the wall-management script.

Workspace boundaries should be changed while the robot is stationary.

### Terminal 3 — Start the Web Dashboard

Run:

`cd ~/moveit2_learning_ws`

`source /opt/ros/humble/setup.bash`

`source install/setup.bash`

`python3 dashboard.py`

Open the following address:

**http://127.0.0.1:5000**

The web interface provides two main execution options:

**Original Mission**

Select and execute a predefined robotic task, including the Full Workflow.

**Smooth A-B-C Experiment**

Configure the trajectory parameters and run the independent quintic trajectory blending experiment.

Only one dashboard-controlled mission should be executed at a time.

## 8. Experimental Outputs

The project generates numerical trajectory data and plots for analysis.

### 8.1 MoveIt 2 Trajectory Analysis

Output directory:

`trajectory_results/`

Typical outputs:

- `trajectory.csv`
- `position.png`
- `velocity.png`
- `acceleration.png`

### 8.2 Cubic and Quintic Comparison

Output directory:

`polynomial_results/`

Typical outputs:

- `cubic_trajectory.csv`
- `quintic_trajectory.csv`
- `position_comparison.png`
- `velocity_comparison.png`
- `acceleration_comparison.png`

### 8.3 Smooth A-B-C Experiment

Output directory:

`smooth_abc_results/`

Typical outputs:

- `smooth_abc.csv`
- `parameters.json`
- `position.png`
- `velocity.png`
- `acceleration.png`

The experiment plots identify the B and C_UP waypoint locations on the time axis.

The generated CSV and plots describe the commanded trajectories. They do not independently measure actual physical joint motion.

Experiment outputs may be overwritten by subsequent runs, so results should be archived separately when comparing parameter configurations.

## 9. Experiment Results and Visualizations

### Joint Position

![Smooth ABC Position](docs/images/smooth_position.png)

### Joint Velocity

![Smooth ABC Velocity](docs/images/smooth_velocity.png)

### Joint Acceleration

![Smooth ABC Acceleration](docs/images/smooth_acceleration.png)

These plots are generated from the Smooth A-B-C trajectory and illustrate the time evolution of the Panda joint commands.

The vertical markers identify the B and C_UP transition locations.

The intended behavior is continuous joint motion through intermediate waypoints, followed by a controlled stop at the placement position.

A rigorous comparison with the original workflow requires recording both trajectories under comparable conditions and evaluating duration, peak velocity, peak acceleration, and transition behavior.

### 9.4 Baseline vs. Quintic Blending Comparison

This experiment evaluates the motion continuity of the
Franka Panda robotic arm using two trajectory execution
methods.

Both methods perform the same object transportation task:

**A (Pickup) → B (Lift) → C_UP (Transfer) → C (Placement)**

#### Method 1: Baseline Trajectory

The baseline experiment uses three independently
planned and executed Cartesian trajectories:

- A → B
- B → C_UP
- C_UP → C

Each trajectory is executed separately through MoveIt 2.

The robot completes one motion segment before starting
the next, introducing stop-and-start behavior at the
intermediate waypoints.

#### Method 2: Quintic Trajectory Blending

The proposed approach generates a continuous joint
trajectory using quintic polynomial interpolation.

The algorithm:

- Collects joint-space waypoints from MoveIt 2 planning.
- Calculates intermediate waypoint velocities and accelerations.
- Applies quintic interpolation between adjacent waypoints.
- Maintains position, velocity, and acceleration continuity.
- Allows nonzero velocity at intermediate waypoints.
- Applies trajectory timing and motion constraint checks.
- Executes the resulting trajectory using MoveIt 2.

The goal is to improve motion continuity and reduce
unnecessary stopping between consecutive movements.

#### Velocity Comparison

The following graph compares the maximum absolute
joint velocity across the seven Panda joints.

![Baseline vs Quintic Velocity Comparison](docs/images/comparison_velocity.png)

#### Acceleration Comparison

The following graph compares the maximum absolute
joint acceleration across the seven Panda joints.

![Baseline vs Quintic Acceleration Comparison](docs/images/comparison_acceleration.png)

#### Experimental Discussion

The baseline approach executes the motion in separate
segments, while the quintic approach constructs a
continuous trajectory through intermediate waypoints.

The comparison focuses on:

- Velocity behavior near B and C_UP.
- Acceleration behavior near trajectory transitions.
- Peak joint velocity and acceleration.
- Overall commanded trajectory duration.
- Motion continuity between consecutive segments.

The two methods use different trajectory timing
strategies, so differences in execution duration and
peak values cannot be attributed solely to blending.

The graphs represent commanded trajectories rather
than independently measured physical robot motion.

Furthermore, the maximum absolute joint velocity and
acceleration plots provide an overall motion summary.
Individual joint curves are needed to evaluate
continuity for each joint in detail.

This experiment demonstrates how custom polynomial
trajectory generation can be integrated with the
MoveIt 2 execution interface in a Panda Fake Hardware
environment.

## 10. Project Development Progress

| Stage | Development |
|---|---|
| 1 | Panda MoveIt 2 environment setup |
| 2 | Workcell geometry and collision-object management |
| 3 | Pick-and-place mission definitions and execution |
| 4 | RRTConnect and Cartesian motion integration |
| 5 | Adjustable virtual workspace boundaries |
| 6 | Flask-based robot mission dashboard |
| 7 | Seven-joint trajectory analysis and visualization |
| 8 | Cubic and quintic polynomial interpolation |
| 9 | Continuous quintic trajectory blending |
| 10 | Dashboard-based trajectory parameter configuration |

The project is being developed incrementally, with each stage adding a new robotics capability while retaining the previous workcell features.

## 11. Current Limitations

- The project has only been validated in a MoveIt 2 Fake Hardware environment.
- No physical robot deployment is provided.
- The custom blending algorithm is implemented in joint space.
- Sampled collision checking does not guarantee continuous collision avoidance.
- Exact Cartesian path preservation is not guaranteed after joint-space blending.
- Velocity and acceleration limits are checked, but jerk constraints are not explicitly enforced.
- RRTConnect is used through OMPL and does not guarantee globally optimal solutions.
- The project does not implement dynamic obstacle avoidance during trajectory execution.
- Plotted trajectory commands are not equivalent to independently measured hardware motion.
- The interface is intended for controlled local experiments rather than production deployment.

## 12. Future Development

Possible extensions include:

- Quantitative comparison between independent segment execution and continuous trajectory blending
- Analysis of execution feedback from joint-state measurements
- Improved time parameterization and jerk-constrained trajectory generation
- Additional motion planning and trajectory optimization algorithms
- Extended motion planning experiments using a physics-based robot simulator
- Evaluation on other industrial manipulators

These are future directions rather than features already implemented.

## 13. References and Acknowledgments

This project uses established robotics software and open-source components:

- [ROS 2](https://docs.ros.org/)
- [MoveIt 2](https://moveit.picknik.ai/)
- [OMPL](https://ompl.kavrakilab.org/)
- [pymoveit2 by Andrej Orsula](https://github.com/AndrejOrsula/pymoveit2)

The project builds upon the Panda MoveIt 2 demonstration environment and the `pymoveit2` interface.

The task definitions, workcell configuration, Flask dashboard, trajectory analysis scripts, polynomial interpolation experiments, and custom trajectory blending integration are maintained within this project.

**AI Assistance Disclosure**

OpenAI ChatGPT was used to assist with code development, debugging, mathematical explanations, and technical documentation.

The application integration and experiments were carried out using the project's Panda MoveIt 2 development environment.

## 14. License and Usage

Copyright © 2026, repository author.

Original project code is provided with all rights reserved unless a separate license is explicitly added.

Third-party components remain subject to their respective licenses.

This repository is intended for education, experimentation, and robotics engineering portfolio demonstration.
