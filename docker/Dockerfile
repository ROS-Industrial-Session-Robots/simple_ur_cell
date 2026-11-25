# syntax=docker/dockerfile:1
# desktop, not desktop-full: desktop-full ships Gazebo (see simple_ur_cell_gz_sim)
FROM osrf/ros:jazzy-desktop

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# Build tools and the RMW choice only; package dependencies come from the package.xml files (rosdep below)
RUN apt-get update && apt-get install -y --no-install-recommends \
    git \
    openssh-client \
    python3-colcon-common-extensions \
    python3-vcstool \
    ros-jazzy-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ros2_ws

# Import the external description repos.
# The dependencies use git@ URLs: forward the host SSH agent (compose: build.ssh).
COPY dependencies.repos /ros2_ws/src/simple_ur_cell/dependencies.repos
RUN --mount=type=ssh \
    mkdir -p -m 700 /root/.ssh \
    && GIT_SSH_COMMAND="ssh -o StrictHostKeyChecking=accept-new" \
       vcs import /ros2_ws/src < /ros2_ws/src/simple_ur_cell/dependencies.repos

# Optional, lab only: the automatic tool changer description (not public), e.g.
# TOOL_CHANGER_REPO=git@github.com:<owner>/automatic_tool_changer_description.git in docker/.env
ARG TOOL_CHANGER_REPO=""
RUN --mount=type=ssh \
    if [[ -n "${TOOL_CHANGER_REPO}" ]]; then \
      GIT_SSH_COMMAND="ssh -o StrictHostKeyChecking=accept-new" \
        git clone --depth 1 "${TOOL_CHANGER_REPO}" /ros2_ws/src/automatic_tool_changer_description; \
    fi

# System dependencies of the packages built below. Only the package.xml files are copied, so code
# changes keep this layer cached.
COPY simple_ur_cell_bringup/package.xml /ros2_ws/src/simple_ur_cell/simple_ur_cell_bringup/
COPY simple_ur_cell_description/package.xml /ros2_ws/src/simple_ur_cell/simple_ur_cell_description/
COPY simple_ur_cell_moveit_config/package.xml /ros2_ws/src/simple_ur_cell/simple_ur_cell_moveit_config/
RUN apt-get update && rosdep update --rosdistro jazzy \
    && rosdep install -y --rosdistro jazzy --ignore-src \
       --from-paths $(colcon list --packages-up-to simple_ur_cell_bringup simple_ur_cell_moveit_config --paths-only) \
    && rm -rf /var/lib/apt/lists/*

COPY . /ros2_ws/src/simple_ur_cell

RUN source /opt/ros/jazzy/setup.bash && \
    colcon build --symlink-install \
      --packages-up-to simple_ur_cell_bringup simple_ur_cell_moveit_config \
        $(colcon list --names-only --packages-select automatic_tool_changer_description)

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "simple_ur_cell_bringup", "start_cell.launch.py", "use_mock_hardware:=true"]
