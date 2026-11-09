# syntax=docker/dockerfile:1
# desktop, not desktop-full: desktop-full ships Gazebo (see simple_ur_cell_gz_sim)
FROM osrf/ros:jazzy-desktop

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# Install the UR driver and controllers, RealSense D435i description, MoveIt 2, and VCS tools
RUN apt-get update && apt-get install -y --no-install-recommends \
    git \
    mesa-utils \
    openssh-client \
    python3-colcon-common-extensions \
    python3-numpy \
    python3-vcstool \
    ros-jazzy-effort-controllers \
    ros-jazzy-moveit \
    ros-jazzy-pose-broadcaster \
    ros-jazzy-position-controllers \
    ros-jazzy-realsense2-description \
    ros-jazzy-rmw-cyclonedds-cpp \
    ros-jazzy-ur-client-library \
    ros-jazzy-ur-controllers \
    ros-jazzy-ur-description \
    ros-jazzy-ur-robot-driver \
    ros-jazzy-velocity-controllers \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ros2_ws

# Copy simple_ur_cell and import external description repos if not mounted from workspace
COPY . /ros2_ws/src/simple_ur_cell
# The dependencies use git@ URLs: forward the host SSH agent (compose: build.ssh).
RUN --mount=type=ssh \
    mkdir -p -m 700 /root/.ssh \
    && GIT_SSH_COMMAND="ssh -o StrictHostKeyChecking=accept-new" \
       vcs import /ros2_ws/src < /ros2_ws/src/simple_ur_cell/dependencies.repos

RUN source /opt/ros/jazzy/setup.bash && \
    colcon build --symlink-install \
      --packages-up-to simple_ur_cell_bringup simple_ur_cell_moveit_config

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "simple_ur_cell_bringup", "start_cell.launch.py", "use_mock_hardware:=true"]
