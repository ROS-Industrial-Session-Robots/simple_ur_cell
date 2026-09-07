# Simple UR Cell

A compact ROS 2 workcell model consisting of a table, a Universal Robots arm,
and a Schunk gripper. The repository includes both a reusable robot-description
package and a MoveIt 2 configuration for motion-planning experiments.

## Packages

| Package | Purpose |
| --- | --- |
| `simple_ur_cell_description` | Xacro model, RViz configuration, and a launch file for inspecting the workcell. |
| `simple_ur_cell_moveit_config` | MoveIt 2 planning, kinematics, controller, and RViz configuration for the default UR5e/Schunk EGP64 cell. |

The description package reuses models from:

- [`ur_description`](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description)
- [`example_table_description`](https://github.com/ISW-IPA-Collaboration/example_table_description)
- [`schunk_gripper_description`](https://github.com/ISW-IPA-Collaboration/schunk_gripper_description)

The two project-specific description repositories are listed in
[`dependencies.repos`](dependencies.repos). ROS packages available through the
ROS distribution, including `ur_description` and MoveIt 2, are installed with
`rosdep`.

## Installation

The commands below assume ROS 2 Jazzy is installed. Replace `jazzy` with your
ROS distribution if you use another supported release.

Create a workspace and clone this repository:

```bash
source /opt/ros/jazzy/setup.bash

mkdir -p ~/simple_ur_cell_ws/src
cd ~/simple_ur_cell_ws
git clone git@github.com:ISW-IPA-Collaboration/simple_ur_cell.git src/simple_ur_cell
```

Import the source dependencies:

```bash
vcs import src < src/simple_ur_cell/dependencies.repos
```

Install the remaining dependencies and build the workspace:

```bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y

colcon build --symlink-install
source install/setup.bash
```

Source `install/setup.bash` in every new terminal before launching a package.

## View the workcell in RViz

Launch the default UR5e with a Schunk EGP64 gripper:

```bash
ros2 launch simple_ur_cell_description view_cell.launch.py
```

The description launch file accepts the following arguments:

| Argument | Default | Values / meaning |
| --- | --- | --- |
| `ur_type` | `ur5e` | `ur3`, `ur3e`, `ur5`, `ur5e`, `ur10`, `ur10e`, `ur16e`, `ur20`, or `ur30` |
| `gripper_type` | `egp64` | `egp64` or `egu50` |
| `gripper_rotation` | `0.0` | Gripper rotation at the robot flange, in radians |
| `tf_prefix` | empty | Optional prefix for robot and gripper frame names |

For example:

```bash
ros2 launch simple_ur_cell_description view_cell.launch.py \
  ur_type:=ur10e \
  gripper_type:=egu50 \
  gripper_rotation:=1.5708 \
  tf_prefix:=cell_1_
```

## Run the MoveIt demo

Start the self-contained MoveIt demo with fake hardware:

```bash
ros2 launch simple_ur_cell_moveit_config demo.launch.py
```

The supplied MoveIt configuration targets the default UR5e and EGP64 model.
It provides the `ur_arm` and `gripper` planning groups and named arm and gripper
states. Changing the robot or gripper in the description does not automatically
regenerate the corresponding SRDF, kinematics, joint limits, or collision
configuration.

## Repository layout

```text
simple_ur_cell/
├── dependencies.repos
├── simple_ur_cell_description/
│   ├── launch/
│   ├── rviz/
│   └── urdf/
└── simple_ur_cell_moveit_config/
    ├── config/
    └── launch/
```

## Troubleshooting

- If ROS cannot find a package, source both `/opt/ros/<distro>/setup.bash` and
  the workspace's `install/setup.bash`.
- If a Xacro dependency is missing, rerun the `vcs import` and `rosdep install`
  commands from the workspace root.
- If the workspace was built for a different ROS distribution, use a clean
  workspace build before switching distributions.

## License

Licensing information is declared in each package's `package.xml`. The
description package also includes its BSD 3-Clause [`LICENSE`](simple_ur_cell_description/LICENSE).
