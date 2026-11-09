#!/usr/bin/env bash
# Install ROS 2 Jazzy + Gazebo Harmonic host dependencies for simple_ur_cell
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS_DIR="$(cd "${REPO_DIR}/../.." && pwd)"

echo "[simple_ur_cell] Workspace root: ${WS_DIR}"

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo "ERROR: /opt/ros/jazzy/setup.bash not found. Install ROS 2 Jazzy first." >&2
  exit 1
fi

# Temporarily disable nounset while sourcing ROS setup.bash
set +u
source /opt/ros/jazzy/setup.bash
set -u

# 1. Import VCS source dependencies (example_table_description, schunk_gripper_description)
if [[ ! -d "${WS_DIR}/src/example_table_description" || ! -d "${WS_DIR}/src/schunk_gripper_description" ]]; then
  echo "[simple_ur_cell] Importing source repositories from dependencies.repos..."
  vcs import "${WS_DIR}/src" < "${REPO_DIR}/dependencies.repos"
fi

# 2. Install apt packages for Gazebo Harmonic, UR5e simulation/driver, RealSense D435i meshes, and MoveIt 2
echo "[simple_ur_cell] Installing ROS 2 Jazzy + Gazebo Harmonic apt packages..."
sudo apt-get update
sudo apt-get install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool \
  ros-jazzy-controller-manager \
  ros-jazzy-force-torque-sensor-broadcaster \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-joint-state-broadcaster \
  ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-joint-trajectory-controller \
  ros-jazzy-moveit \
  ros-jazzy-position-controllers \
  ros-jazzy-realsense2-description \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-ros-gz-bridge \
  ros-jazzy-ros-gz-sim \
  ros-jazzy-rviz2 \
  ros-jazzy-ur-client-library \
  ros-jazzy-ur-controllers \
  ros-jazzy-ur-description \
  ros-jazzy-ur-robot-driver \
  ros-jazzy-ur-simulation-gz \
  ros-jazzy-velocity-controllers \
  ros-jazzy-xacro

# 3. Resolve any remaining package.xml dependencies for the cell packages
# Note: gazebo_ros is Gazebo Classic (deprecated/unavailable in Jazzy); skip it for schunk_gripper_description
rosdep update --rosdistro=jazzy || true
rosdep install \
  --from-paths \
    "${REPO_DIR}" \
    "${WS_DIR}/src/example_table_description" \
    "${WS_DIR}/src/schunk_gripper_description" \
  --ignore-src \
  --rosdistro jazzy \
  --skip-keys="gazebo_ros" \
  -r -y

echo "[simple_ur_cell] Host dependencies installed successfully."
echo "Next steps:"
echo "  cd ${WS_DIR}"
echo "  colcon build --symlink-install --packages-up-to simple_ur_cell_bringup simple_ur_cell_gazebo simple_ur_cell_moveit_config"
echo "  source install/setup.bash"
echo "  ros2 launch simple_ur_cell_gazebo start_cell_gazebo.launch.py"
