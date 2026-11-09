# Simple UR Cell (Vision & Pick-and-Place Simulation)

A modular ROS 2 Jazzy workcell model and **Gazebo Harmonic** (`gz-sim` 8) simulation featuring:
- A Universal Robots **UR5e** manipulator mounted on `example_table` (`z = 0.84 m`).
- The **Schunk EGU 50 parallel electric gripper** with custom **10.5 cm rectangular block fingers** (40 mm width × 15 mm thickness × 105 mm height, TCP frame `egu50_tool0` at `0.178 m` from the gripper base) mounted via the 5 mm wrist flange adaptor (with `white_vacuum` and `egp64` still selectable via `gripper_type`).
- **Three Intel RealSense D435i RGB-D cameras** (`camera_1` side/angled, `camera_2` wrist-mounted, `camera_3` overhead) plus aluminum gantry/support structures from `embodied_ai_cell`.
- **Plastic fruit proxies** (`fruit_apple`, `fruit_banana`, `fruit_orange`, `fruit_lemon`) with multi-material 3D meshes and a static sorting tray (`place_tray`) for vision-guided pick-and-place testing (e.g., SAM3 segmentation + Tesseract/MoveIt motion planning).
- Parallel gripper control via **`position_controllers/GripperActionController`** (`/egu50_gripper_controller/gripper_cmd`) and backwards-compatible Trigger services (`/pneumatic_gripper/activate` and `/pneumatic_gripper/deactivate`).

## Packages

| Package | Purpose |
| --- | --- |
| `simple_ur_cell_description` | Xacro robot/cell description, Schunk EGU 50 block fingers macro, multi-camera macros, meshes, and RViz view launch file. |
| `simple_ur_cell_moveit_config` | MoveIt 2 SRDF, kinematics, joint limits, and controller configuration for the UR5e + `egu50` + 3-camera cell. |
| `simple_ur_cell_bringup` | Real UR robot or ros2_control mock hardware: UR driver, `robot_state_publisher` and controllers (`start_cell.launch.py`). No Gazebo dependency. |
| `simple_ur_cell_gazebo` | Gazebo Harmonic world, `gz_ros2_control` URDF wrapper, `ros_gz_bridge` multi-camera/grasp configs, 3D fruit SDF models, gripper action controller, and smoke/pick-and-place test scripts. |

---

## Option A: Native Ubuntu 24.04 + ROS 2 Jazzy Setup

### 1. Install dependencies & build

From the workspace root (e.g., `/home/adm-esa/ros_i_ws`):

```bash
# Install required ROS 2 Jazzy + Gazebo Harmonic apt packages & import VCS repos
./src/simple_ur_cell/scripts/install_host_deps.sh

# Build the cell description, bringup, MoveIt config, and Gazebo simulation packages
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install \
  --packages-up-to simple_ur_cell_bringup simple_ur_cell_gazebo simple_ur_cell_moveit_config

source install/setup.bash
```

### 2. Launch the Gazebo Harmonic simulation

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch simple_ur_cell_gazebo start_cell_gazebo.launch.py
```

Key launch arguments for `start_cell_gazebo.launch.py`:

| Argument | Default | Description |
| --- | --- | --- |
| `ur_type` | `ur5e` | Universal Robots model (`ur3`, `ur3e`, `ur5`, `ur5e`, `ur10`, `ur10e`, `ur16e`, `ur20`, `ur30`) |
| `initial_joint_controller` | `scaled_joint_trajectory_controller` | Active trajectory controller (`FollowJointTrajectory`) |
| `launch_rviz` | `true` | Open RViz 2 with preconfigured camera & TF displays |
| `gazebo_gui` | `true` | Open Gazebo GUI (`false` for headless simulation) |
| `spawn_fruits` | `true` | Automatically spawn the 4 plastic fruits once `/joint_states` settles |
| `suction_distance_threshold` | `0.065` | 3D proximity threshold (m) from `white_vacuum_tool0` to latch onto a fruit |
| `launch_moveit` | `false` | Also launch MoveIt 2 `move_group` with `use_sim_time:=true` |

### 3. Simulated ROS 2 Interfaces (Sim-to-Real Parity)

- **Arm Trajectory Action**: `/scaled_joint_trajectory_controller/follow_joint_trajectory` (`control_msgs/action/FollowJointTrajectory`)
- **Schunk EGU 50 Gripper Action**: `/egu50_gripper_controller/gripper_cmd` (`control_msgs/action/GripperCommand`, stroke 0.0 to 0.051 m)
- **Gripper Trigger Services (Backwards Compatible)**:
  ```bash
  # Open fingers (0.0 stroke) / release
  ros2 service call /pneumatic_gripper/deactivate std_srvs/srv/Trigger "{}"

  # Close fingers (0.045 clamp) / grasp
  ros2 service call /pneumatic_gripper/activate std_srvs/srv/Trigger "{}"
  ```
- **Vacuum Status Topics**: `/pneumatic_gripper/active` (`std_msgs/msg/Bool`), `/pneumatic_gripper/grasped_object` (`std_msgs/msg/String`)
- **RealSense D435i RGB-D Camera Topics** (for `N` in `1`, `2`, `3`):
  - `/camera_N/color/image_raw` (`sensor_msgs/msg/Image`, 640x480 @ 15 Hz)
  - `/camera_N/color/camera_info` (`sensor_msgs/msg/CameraInfo`)
  - `/camera_N/depth/image_rect_raw` (`sensor_msgs/msg/Image`)
  - `/camera_N/depth/camera_info` (`sensor_msgs/msg/CameraInfo`)
  - `/camera_N/depth/color/points` (`sensor_msgs/msg/PointCloud2`)
- **Live Fruit Ground-Truth Poses**: `/model/fruit_<apple|banana|orange|lemon>/pose` (`geometry_msgs/msg/PoseStamped`)

### 4. Smoke Test, Pick-and-Place Demo & Resetting Fruits

With `start_cell_gazebo.launch.py` running in another terminal:

```bash
# Verify all 3 RGB-D cameras, TF frames, vacuum Trigger services, and fruit poses
ros2 run simple_ur_cell_gazebo test_pick_and_place.py --check-only

# Execute an end-to-end virtual pick-and-place of a fruit into the sorting tray
ros2 run simple_ur_cell_gazebo test_pick_and_place.py --execute --fruit fruit_apple

# Reset all fruits back to the tabletop (with optional XY/yaw randomization)
ros2 run simple_ur_cell_gazebo spawn_fruits.py --reset
ros2 run simple_ur_cell_gazebo spawn_fruits.py --reset --jitter 0.025
```

### 5. Inspect URDF Only or MoveIt Fake Hardware

```bash
# Inspect URDF in RViz (supports gripper_type:=white_vacuum|egp64|egu50, enable_cameras:=true|false)
ros2 launch simple_ur_cell_description view_cell.launch.py

# Standalone MoveIt 2 demo with mock ros2_control hardware
ros2 launch simple_ur_cell_moveit_config demo.launch.py
```

### 6. Real Robot or ros2_control Mock Hardware

```bash
# Mock hardware (no robot needed)
ros2 launch simple_ur_cell_bringup start_cell.launch.py use_mock_hardware:=true use_tool_changer:=true

# Real robot (External Control URCap running on the pendant, or headless_mode:=true)
ros2 launch simple_ur_cell_bringup start_cell.launch.py robot_ip:=<robot ip> use_tool_changer:=true
```

---

## Option B: Docker Compose Execution

```bash
xhost +local:docker

cd src/simple_ur_cell/docker
docker compose up --build
```

Headless real robot or mock hardware (do not run them together, nor with the simulation):

```bash
docker compose up -d simple_ur_cell_mock
ROBOT_IP=<robot ip> docker compose up -d simple_ur_cell_real   # HEADLESS_MODE=true to skip the URCap
```

The containers use `network_mode: host` and `ipc: host` so external ROS 2 Jazzy / RosTooling planning and perception containers on the same host share DDS topics and services seamlessly.

---

## License

BSD 3-Clause — see [`LICENSE`](simple_ur_cell_description/LICENSE).
