# syntax=docker/dockerfile:1.6

################################################################################
# Proximity scanner development container (ROS 2 Humble)
#
# Stable OS and tooling layers come first. The rosdep layer is driven only by
# the package manifests, so editing source files never rebuilds the image and
# editing a package.xml rebuilds only the last dependency layer.
################################################################################

FROM ros:humble-ros-base AS base
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=humble \
    COLCON_HOME=/workspaces/ros_ws/.colcon

RUN rm -f /etc/apt/apt.conf.d/docker-clean

# Development tools, plus the Velodyne driver and rosbag2 storage plugins so the
# scanner can run against a live lidar or a recorded point cloud in the same
# container. These are not build dependencies, so no package.xml declares them.
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt/lists,sharing=locked \
    apt-get update \
    && apt-get install -y --no-install-recommends \
        bash-completion \
        build-essential \
        ca-certificates \
        ccache \
        clang \
        clang-format \
        clang-tidy \
        clangd \
        cmake \
        curl \
        gdb \
        git \
        gnupg \
        htop \
        iproute2 \
        iputils-ping \
        jq \
        less \
        lsof \
        nano \
        ninja-build \
        openssh-client \
        procps \
        python3-argcomplete \
        python3-colcon-common-extensions \
        python3-pip \
        python3-pytest \
        python3-rosdep \
        python3-vcstool \
        ripgrep \
        "ros-${ROS_DISTRO}-rosbag2-storage-mcap" \
        "ros-${ROS_DISTRO}-velodyne" \
        sudo \
        tcpdump \
        tmux \
        tree \
        vim \
        wget \
    && rosdep update --rosdistro "${ROS_DISTRO}"

# Copy only the package manifests out of the repository, so the dependency
# layer below is invalidated by package.xml changes and nothing else.
FROM ros:humble-ros-base AS manifests
RUN --mount=type=bind,source=.,target=/in,readonly \
    mkdir -p /workspaces/ros_ws/src \
    && cd /in \
    && find . -name package.xml -not -path './.git/*' -print0 \
    | tar --null -T - -cf - \
    | tar -xf - -C /workspaces/ros_ws/src

FROM base AS dev

ARG USERNAME=dev
ARG USER_UID=1000
ARG USER_GID=1000

ENV ROS_LOG_DIR=/home/${USERNAME}/ros/log \
    ROS_BAG_DIR=/home/${USERNAME}/ros/bags \
    CCACHE_DIR=/home/${USERNAME}/.cache/ccache \
    PATH=/home/${USERNAME}/.local/bin:${PATH}

# /.jbdevcontainer holds the JetBrains backend. Creating it here, owned by the
# dev user, makes the named volume mounted there start with the right owner.
RUN groupadd --gid "${USER_GID}" "${USERNAME}" \
    && useradd --uid "${USER_UID}" --gid "${USER_GID}" -m -s /bin/bash "${USERNAME}" \
    && usermod -aG sudo,dialout,video "${USERNAME}" \
    && echo "${USERNAME} ALL=(root) NOPASSWD:ALL" > "/etc/sudoers.d/${USERNAME}" \
    && chmod 0440 "/etc/sudoers.d/${USERNAME}" \
    && mkdir -p \
        /workspaces/ros_ws/src \
        /workspaces/ros_ws/build \
        /workspaces/ros_ws/install \
        /workspaces/ros_ws/log \
        "${COLCON_HOME}" \
        "${ROS_LOG_DIR}" \
        "${ROS_BAG_DIR}" \
        "${CCACHE_DIR}" \
        "/home/${USERNAME}/.local/bin" \
        /.jbdevcontainer \
    && chown -R "${USERNAME}:${USERNAME}" \
        /workspaces/ros_ws \
        "/home/${USERNAME}/ros" \
        "/home/${USERNAME}/.cache" \
        "/home/${USERNAME}/.local" \
        /.jbdevcontainer

# The shell environment lives in /etc rather than ~/.bashrc because the home
# directory is a persistent volume that the image does not own.
RUN cat <<'EOF' >> /etc/bash.bashrc

# ROS 2 workspace environment (proximity scanner devcontainer)
source /opt/ros/humble/setup.bash

if [ -f /workspaces/ros_ws/install/setup.bash ]; then
  source /workspaces/ros_ws/install/setup.bash
fi
EOF

# Install every build, run and test dependency the packages declare.
COPY --from=manifests /workspaces/ros_ws/src /workspaces/ros_ws/src

RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt/lists,sharing=locked \
    apt-get update \
    && source "/opt/ros/${ROS_DISTRO}/setup.bash" \
    && rosdep install -y \
        --rosdistro "${ROS_DISTRO}" \
        --from-paths /workspaces/ros_ws/src \
        --ignore-src \
    && rm -rf /workspaces/ros_ws/src/*

USER ${USERNAME}
WORKDIR /workspaces/ros_ws
