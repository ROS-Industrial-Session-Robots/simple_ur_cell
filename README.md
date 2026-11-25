# Simple UR Cell

A modular ROS 2 Jazzy workcell description with bringup for the real robot and ros2_control mock hardware:
- A Universal Robots **UR5e** manipulator mounted on `example_table` (`z = 0.84 m`).
- The **Schunk EGU 50 parallel electric gripper** with custom **10.5 cm rectangular block fingers** (40 mm width × 15 mm thickness × 105 mm height, TCP frame `egu50_tool0` at `0.178 m` from the gripper base) mounted via the 5 mm wrist flange adaptor (with `white_vacuum` and `egp64` still selectable via `gripper_type`), optionally on the **automatic tool changer** (`use_tool_changer:=true`, lab only: see [Automatic tool changer](#automatic-tool-changer-lab-only)).
- **Three Intel RealSense D435i RGB-D cameras** (`camera_1` side/angled, `camera_2` wrist-mounted, `camera_3` overhead) plus aluminum gantry/support structures from `embodied_ai_cell`.

The Gazebo Harmonic simulation of this cell lives in [`simple_ur_cell_gz_sim`](https://github.com/326-group/simple_ur_cell_gz_sim).

## Packages

| Package | Purpose |
| --- | --- |
| `simple_ur_cell_description` | Xacro robot/cell description, Schunk EGU 50 block fingers macro, multi-camera macros, meshes, and RViz view launch file. No simulator or driver dependency. |
| `simple_ur_cell_bringup` | Real UR robot or ros2_control mock hardware: controlled URDF, UR driver, `robot_state_publisher` and controllers (`start_cell.launch.py`). |
| `simple_ur_cell_moveit_config` | MoveIt 2 SRDF, kinematics, joint limits, and controller configuration for the UR5e + `egu50` + 3-camera cell. |

---

## Option A: Native Ubuntu 24.04 + ROS 2 Jazzy Setup

### 1. Install dependencies & build

From the workspace root (e.g., `/home/adm-esa/ros_i_ws`):

```bash
# Import VCS repos & install the system dependencies declared in the package.xml files (rosdep)
./src/simple_ur_cell/scripts/install_host_deps.sh

# Build the cell description, bringup, and MoveIt config packages
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install \
  --packages-up-to simple_ur_cell_bringup simple_ur_cell_moveit_config

source install/setup.bash
```

### 2. Inspect URDF Only or MoveIt Fake Hardware

```bash
# Inspect URDF in RViz (supports gripper_type:=white_vacuum|egp64|egu50, enable_cameras:=true|false)
ros2 launch simple_ur_cell_description view_cell.launch.py

# Standalone MoveIt 2 demo with mock ros2_control hardware
ros2 launch simple_ur_cell_moveit_config demo.launch.py
```

### 3. Real Robot or ros2_control Mock Hardware

```bash
# Mock hardware (no robot needed)
ros2 launch simple_ur_cell_bringup start_cell.launch.py use_mock_hardware:=true

# Real robot (External Control URCap running on the pendant, or headless_mode:=true)
ros2 launch simple_ur_cell_bringup start_cell.launch.py robot_ip:=<robot ip>
```

Add `use_tool_changer:=true` for the EGU 50 on the automatic tool changer (lab only, see below).

---

## Option B: Docker Compose Execution

Headless real robot or mock hardware (do not run them together, nor with the simulation):

```bash
cd src/simple_ur_cell/docker
docker compose build   # forwards the SSH agent for the git@ dependencies (ssh-add first)

docker compose up -d simple_ur_cell_mock
ROBOT_IP=<robot ip> docker compose up -d simple_ur_cell_real   # HEADLESS_MODE=true to skip the URCap
```

The containers use `network_mode: host` and `ipc: host` so external ROS 2 Jazzy / RosTooling planning and perception containers on the same host share DDS topics and services seamlessly.

### Descriptions image

`simple_ur_cell_descriptions:jazzy` is a data-only image (`FROM scratch`) with the descriptions as one ament prefix in `/opt/robot_descriptions`: the cell packages, the MoveIt config (for the SRDF), the source description repos, and the apt description packages they declare (e.g. `ur_description`). Other containers mount it read-only instead of building the descriptions themselves, e.g. [`revised_planning_server`](https://github.com/ISW-IPA-Collaboration/revised_planning_server) (`ROBOT_DESCRIPTIONS_IMAGE` in its `docker/.env`). [`docker/robot.env`](docker/robot.env), installed as `/opt/robot_descriptions/robot.env`, tells those containers how to load the robot: URDF, Tesseract SRDF (`simple_ur_cell_moveit_config/config/simple_ur_cell_tesseract.srdf.xacro`, with the UR kinematics in `tesseract_kinematics_plugins.yaml`), the MoveIt SRDF (`MOVEIT_SEMANTIC_FILE=config/simple_ur_cell.srdf.xacro`, used e.g. by `move_group_server`) and their xacro arguments (`XACRO_ARGS`: `use_tool_changer:=false`, or `true` in an image built with the tool changer). To build it:

```bash
docker compose --profile descriptions build simple_ur_cell_descriptions
```

## Automatic tool changer (lab only)

With `use_tool_changer:=true`, the EGU 50 sits on the automatic tool changer, as on the real robot. Its description, `automatic_tool_changer_description`, is **not public** and is not a dependency of this repository: without it, the cell builds and runs with `use_tool_changer:=false` (the default).

- **Native:** clone `automatic_tool_changer_description` into the workspace (`src/`), build, and pass `use_tool_changer:=true` to `start_cell.launch.py` / `view_cell.launch.py`.
- **Docker:** copy `docker/.env.example` to `docker/.env` and set `TOOL_CHANGER_REPO` (its git URL, cloned through the SSH agent) and `USE_TOOL_CHANGER=true`, then rebuild (`docker compose build`, and the descriptions image: its `robot.env` then sets `use_tool_changer:=true`).

The MoveIt and Tesseract SRDFs (`simple_ur_cell.srdf.xacro`, `simple_ur_cell_tesseract.srdf.xacro`) add the tool changer collision pairs (`tool_changer_collisions.srdf.xacro`) when `use_tool_changer` is true: pass the same value as for the URDF.

---

## License

BSD 3-Clause — see [`LICENSE`](simple_ur_cell_description/LICENSE).
