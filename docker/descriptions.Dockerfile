# syntax=docker/dockerfile:1
# Data-only image with the cell descriptions (URDF, SRDF, meshes) and the description packages they
# depend on, as one ament prefix in /opt/robot_descriptions. Other containers mount it read-only
# (docker image mount), e.g. revised_planning_server, so they need no rebuild to switch robots.
# The image cannot run: it contains nothing else.
FROM osrf/ros:jazzy-desktop AS build

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    git \
    openssh-client \
    python3-colcon-common-extensions \
    python3-vcstool \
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

# System dependencies of the description (the MoveIt config is only needed for its SRDF, so its
# dependencies are not installed). Only the package.xml is copied, so code changes keep this
# layer cached.
COPY simple_ur_cell_description/package.xml /ros2_ws/src/simple_ur_cell/simple_ur_cell_description/
RUN apt-get update && rosdep update --rosdistro jazzy \
    && rosdep install -y --rosdistro jazzy --ignore-src \
       --from-paths $(colcon list --packages-up-to simple_ur_cell_description --paths-only) \
    && rm -rf /var/lib/apt/lists/*

COPY . /ros2_ws/src/simple_ur_cell

ARG PREFIX=/opt/robot_descriptions

RUN source /opt/ros/jazzy/setup.bash \
    && colcon build --merge-install --install-base "${PREFIX}" \
       --packages-up-to simple_ur_cell_description simple_ur_cell_moveit_config \
         $(colcon list --names-only --packages-select automatic_tool_changer_description) \
       --cmake-args -DBUILD_TESTING=OFF

# Add the apt-installed packages the descriptions declare (e.g. ur_description) to the same
# prefix: their share directory and ament index entry, no libraries. Containers mounting the
# image append the prefix to AMENT_PREFIX_PATH, so their own packages take precedence.
RUN index=share/ament_index/resource_index/packages \
    && for key in $(rosdep keys --ignore-src \
         --from-paths $(colcon list --packages-up-to simple_ur_cell_description --paths-only)); do \
         if [[ -f "/opt/ros/jazzy/${index}/${key}" && -d "/opt/ros/jazzy/share/${key}" ]]; then \
           cp -a "/opt/ros/jazzy/share/${key}" "${PREFIX}/share/" \
           && cp "/opt/ros/jazzy/${index}/${key}" "${PREFIX}/${index}/"; \
         fi; \
       done

# How to load the robot from this image (URDF, SRDF, xacro arguments)
COPY docker/robot.env ${PREFIX}/robot.env
# With the tool changer in the image, load it by default (URDF and SRDF)
RUN if [[ -n "${TOOL_CHANGER_REPO}" ]]; then \
      sed -i 's/use_tool_changer:=false/use_tool_changer:=true/' "${PREFIX}/robot.env"; \
    fi

FROM scratch
ARG PREFIX=/opt/robot_descriptions
COPY --from=build ${PREFIX} ${PREFIX}
