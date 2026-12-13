# SCARA Trajectory Planning with Dynamic Movement Primitives

MATLAB simulation of a SCARA robot performing a conveyor-based assembly task, combining Cartesian trajectory planning, analytical inverse kinematics, and Dynamic Movement Primitives (DMPs) for position and orientation adaptation.

Developed by **Dimitrios Psarras** for a university Robotics course (2026).

## Nominal 3D assembly trajectory

The plot follows the end effector through the simulated pickup, transfer, assembly, and return. This nominal Cartesian path provides the reference for the adaptation experiment below.

![Nominal 3D Cartesian trajectory of the SCARA end effector](media/nominal-cartesian-trajectory.jpg)

*Nominal trajectory from Figure 6 of the [technical report](docs/report.pdf#page=12).*

[Run the nominal trajectory in MATLAB](matlab/run_baseline.m) · [Watch the baseline animation](media/scara_animation.mp4)

## Result snapshot

The **12 s simulated assembly cycle** combines piecewise quintic motion, analytical inverse kinematics, and DMP adaptation. The plot compares the training trajectory with the adapted end-effector trajectories for two displaced assembly targets. In the separate pose experiment, the targets also rotate by **+20°** and **−25°**.

![End-effector position from the training trajectory and two DMP adaptations](media/dmp-training-vs-adapted-trajectories.jpg)

*Position adaptation in simulation, from Figure 12 of the [technical report](docs/report.pdf#page=20).*

[Watch the DMP animation](media/scara_animation_part2_dmp.mp4) · [See the position experiment in MATLAB](matlab/run_dmp_position.m)

## Overview

The robot picks up a moving component from conveyor A, transfers it to a second component on conveyor B, performs a 90-degree assembly rotation, releases the assembled component, and returns to its initial pose.

The nominal assembly cycle lasts **12 seconds**. Conveyor A moves at **0.3 m/s**; the gripper follows the component during a **0.5-second** closing interval. Assembly takes place while conveyor B is stationary, with another **0.5-second** interval for gripper opening.

This repository contains a **kinematic simulation**, not a physical robot deployment. Object position and orientation offsets are supplied as simulation parameters.



## Features:

* Four-joint SCARA model using Peter Corke's Robotics Toolbox for MATLAB.
* Piecewise quintic Cartesian trajectories with prescribed waypoint position, velocity, and acceleration.
* Analytical inverse kinematics and Jacobian-based joint velocity calculation.
* DMP training with 30 Gaussian basis functions and trajectory generation using `ode45`.
* Three-cycle simulations with object position offsets and optional orientation offsets.
* End-effector and joint position/velocity plots, DMP comparison plots, and robot animations.

## Repository layout

|Path|Purpose|
|-|-|
|`matlab/run\_baseline.m`|Nominal trajectory, joint-space analysis, plots, and animation|
|`matlab/run\_dmp\_position.m`|Three assembly cycles with position adaptation|
|`matlab/run\_dmp\_pose.m`|Three assembly cycles with position and orientation adaptation|
|`matlab/create\_robot.m`|SCARA model and initial joint configuration|
|`matlab/effector\_trajectory.m`|Piecewise quintic trajectory generation|
|`matlab/joint\_space.m`|Analytical inverse kinematics and joint velocities|
|`matlab/dmp\_training.m`|DMP parameter and weight estimation|
|`matlab/dmp\_trajectory.m`|Spatial scaling and DMP integration|
|`docs/report.pdf`|Full technical report in Greek|
|`media/`|Recorded animations and preview images|

## Requirements

* MATLAB with graphics support.
* [Peter Corke's Robotics Toolbox for MATLAB](https://petercorke.com/toolboxes/robotics-toolbox/), including its required dependencies.

Tested on MATLAB R2026a Update 3 (26.1.0.3276743) on Windows.

## Running the simulations

1. Download or clone this repository.
2. Initialize the external Robotics Toolbox in MATLAB.
3. Set MATLAB's Current Folder to this repository's `matlab` directory.
4. Run one of the following commands:

```matlab
run_baseline
```

```matlab
run_dmp_position
```

```matlab
run_dmp_pose
```

Each script constructs its own reference trajectory and can be run independently; running the baseline first is not required. The scripts clear workspace variables, close figures, and open new result figures.

## DMP experiments

|Cycle|Position offset `\[dx, dy, dz]` (m)|Object rotation offset for pose experiment|
|-|-|-|
|1|`\[0, 0, 0]`|0 degrees|
|2|`\[-0.2, 0.2, 0]`|+20 degrees|
|3|`\[0.4, -0.15, 0]`|-25 degrees|

The end-effector orientation is represented by a scalar angle about the negative world z-axis. Its sign convention differs from an object rotation defined about positive world z.

In the position experiment, DMPs are trained on **P4.5 to P9** and **P9 to P10**. Orientation follows the reference trajectory.

In the pose experiment, DMPs are trained separately on **P4.5 to P5**, **P5 to P9**, and **P9 to P10**. Both position and orientation are adapted. The zero-offset first cycle uses the reference trajectory directly.

The numerical sampling interval is **0.001 s**. Animation displays a subsampled joint trajectory; playback timing should not be interpreted as measured robot execution time.

## Results and documentation

Read the [technical report](docs/report.pdf) for the mathematical derivation and submitted simulation results.

![SCARA simulation preview](media/scara_animation_preview.png)

* [Baseline animation](media/scara_animation.mp4)
* [DMP animation](media/scara_animation_part2_dmp.mp4)

The scripts display animations using `scara.plot`; they do not automatically export the MP4 files above. The report and recordings document the original coursework submission and may differ from subsequent code revisions, including waypoint edits.

## Scope and limitations

* Motion planning and validation are performed at the kinematic level; actuator dynamics and torque limits are not modeled.
* Clearance is addressed through waypoint selection, without an automated collision detection system.
* Successful execution and visualization do not establish feasibility on physical hardware.

## Credits

The `create\_robot.m` model was supplied as part of the course assignment. The trajectory generation, inverse kinematics implementation, DMP implementation, and experiment scripts form the project implementation. Peter Corke's Robotics Toolbox is an external dependency and retains its own licensing terms.

