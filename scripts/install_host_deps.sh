#!/usr/bin/env bash
# Install ROS 2 Jazzy host dependencies for simple_ur_cell (the simulation is in simple_ur_cell_gz_sim).
# Package dependencies come from the package.xml files via rosdep.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS_DIR="$(cd "${REPO_DIR}/../.." && pwd)"
PACKAGES=(simple_ur_cell_bringup simple_ur_cell_moveit_config)

echo "[simple_ur_cell] Workspace root: ${WS_DIR}"

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo "ERROR: /opt/ros/jazzy/setup.bash not found. Install ROS 2 Jazzy first." >&2
  exit 1
fi

# Temporarily disable nounset while sourcing ROS setup.bash
set +u
source /opt/ros/jazzy/setup.bash
set -u

# 1. Build and dependency tools
echo "[simple_ur_cell] Installing colcon, vcstool and rosdep..."
sudo apt-get update
sudo apt-get install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool

# 2. Import VCS source dependencies (example_table_description, schunk_gripper_description, ...)
if [[ ! -d "${WS_DIR}/src/example_table_description" || ! -d "${WS_DIR}/src/schunk_gripper_description" ]]; then
  echo "[simple_ur_cell] Importing source repositories from dependencies.repos..."
  vcs import "${WS_DIR}/src" < "${REPO_DIR}/dependencies.repos"
fi

# 3. Install the system dependencies declared in the package.xml files of the packages we build
# Note: gazebo_ros is Gazebo Classic (deprecated/unavailable in Jazzy); skip it for schunk_gripper_description
if [[ ! -d /etc/ros/rosdep/sources.list.d ]]; then
  sudo rosdep init
fi
rosdep update --rosdistro=jazzy
mapfile -t PACKAGE_PATHS < <(colcon list --base-paths "${WS_DIR}/src" --packages-up-to "${PACKAGES[@]}" --paths-only)
rosdep install \
  --from-paths "${PACKAGE_PATHS[@]}" \
  --ignore-src \
  --rosdistro jazzy \
  --skip-keys="gazebo_ros" \
  -r -y

echo "[simple_ur_cell] Host dependencies installed successfully."
echo "Next steps:"
echo "  cd ${WS_DIR}"
echo "  colcon build --symlink-install --packages-up-to ${PACKAGES[*]}"
echo "  source install/setup.bash"
echo "  ros2 launch simple_ur_cell_bringup start_cell.launch.py use_mock_hardware:=true"
