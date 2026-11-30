# The ArcSim image: ROS 2 Humble, Gazebo Harmonic and ros_gz, plus OpenCV for
# CV_Detection's yolo_cpp. It holds tools only. ./arc mounts this repository at
# /arc and each dependency at /deps/<name>, and builds the workspace
# (simulation/ + the CV packages) at run time into /arc/workspace.
#
# Derived from controls_odin1_nav@e496d03:docker/Dockerfile.sim, stages "dev"
# and "autoaim" merged into one, because every ArcSim scenario needs the same
# tools. That repository's "runtime" stage (the prebuilt Jetson image) is not
# ported yet: see docs/MIGRATION.md, wave 2.
#
# Base image and ros_gz release come from docker/versions.env, which ./arc
# passes as build arguments. There are no defaults here.
# Build with BuildKit (docker compose does), which sets TARGETARCH.
ARG SIM_BASE_IMAGE
FROM ${SIM_BASE_IMAGE}

ARG USERNAME=ros
ARG USER_UID
ARG USER_GID
# Set by BuildKit to amd64 or arm64.
ARG TARGETARCH
ARG ARC_BUILD_JOBS=2
# Same ros_gz release as the amd64 ros-humble-ros-gzharmonic binary.
ARG ROS_GZ_VERSION

SHELL ["/bin/bash", "-c"]

RUN if [[ -z "${TARGETARCH}" || -z "${ROS_GZ_VERSION}" || -z "${USER_UID}" || -z "${USER_GID}" ]]; then \
        echo "TARGETARCH, ROS_GZ_VERSION, USER_UID and USER_GID must be set." \
            "Build the image with ./arc bootstrap, which reads docker/versions.env."; \
        exit 1; \
    fi

RUN case "${TARGETARCH}" in amd64|arm64) ;; *) echo "Unsupported architecture: ${TARGETARCH}"; exit 1 ;; esac \
    && [[ "${ARC_BUILD_JOBS}" =~ ^[1-9][0-9]*$ ]] && [[ "${ARC_BUILD_JOBS}" -le 64 ]]

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update \
    && apt-get install --yes --no-install-recommends ca-certificates curl \
    && curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
        -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(. /etc/os-release && echo "${VERSION_CODENAME}") main" \
        > /etc/apt/sources.list.d/gazebo-stable.list \
    && rm -rf /var/lib/apt/lists/*

# simulation/sentry_sim/README.md lists the simulator's packages. OpenCV and
# vision_msgs are for the auto-aim simulation: yolo_cpp's only hard build
# dependency that ros-base does not ship, and the armor truth message. Its
# TensorRT, CUDA, camera and GStreamer backends stay off: nothing here runs
# inference or opens a camera.
RUN apt-get update \
    && apt-get install --yes --no-install-recommends \
        build-essential \
        cmake \
        git \
        gz-harmonic \
        libgz-sim8-dev \
        libopencv-dev \
        procps \
        python3-colcon-common-extensions \
        python3-numpy \
        python3-opencv \
        python3-pytest \
        python3-yaml \
        ros-humble-ament-cmake-pytest \
        ros-humble-behaviortree-cpp-v3 \
        ros-humble-foxglove-bridge \
        ros-humble-navigation2 \
        ros-humble-nav2-bringup \
        ros-humble-octomap-server \
        ros-humble-pcl-ros \
        ros-humble-tf-transformations \
        ros-humble-topic-tools \
        ros-humble-robot-state-publisher \
        ros-humble-rqt-image-view \
        ros-humble-rviz2 \
        ros-humble-sensor-msgs-py \
        ros-humble-teleop-twist-keyboard \
        ros-humble-tf2-tools \
        ros-humble-vision-msgs \
        ros-humble-xacro \
    && rm -rf /var/lib/apt/lists/*

# OSRF publishes ros-humble-ros-gzharmonic for amd64 only. On arm64 (Jetson
# AGX Orin), build the same ros_gz release from source against Harmonic.
RUN if [[ "${TARGETARCH}" == "amd64" ]]; then \
        apt-get update \
        && apt-get install --yes --no-install-recommends \
            "ros-humble-ros-gzharmonic=${ROS_GZ_VERSION}-*" \
        && rm -rf /var/lib/apt/lists/*; \
    elif [[ "${TARGETARCH}" == "arm64" ]]; then \
        export GZ_VERSION=harmonic CMAKE_BUILD_PARALLEL_LEVEL="${ARC_BUILD_JOBS}" MAKEFLAGS="-j${ARC_BUILD_JOBS}" \
        && mkdir -p /opt/ros_gz/src \
        && git clone --depth 1 --branch "${ROS_GZ_VERSION}" \
            https://github.com/gazebosim/ros_gz.git /opt/ros_gz/src/ros_gz \
        && apt-get update \
        && rosdep update --rosdistro humble \
        && rosdep install --from-paths /opt/ros_gz/src --ignore-src \
            --rosdistro humble --default-yes -r \
        && source /opt/ros/humble/setup.bash \
        && cd /opt/ros_gz \
        && colcon build --merge-install --executor sequential \
            --packages-up-to ros_gz_bridge ros_gz_sim \
            --cmake-args -DBUILD_TESTING=OFF \
        && rm -rf /opt/ros_gz/build /opt/ros_gz/log /var/lib/apt/lists/* \
        && echo 'source /opt/ros_gz/install/setup.bash' > /etc/profile.d/ros_gz.sh; \
    fi

# Gazebo and RViz windows on a Mac: XQuartz cannot give a container OpenGL above
# 1.4, so on a Mac each window renders on a virtual display (Xvfb, Mesa OpenGL
# 4.5) and is shown over VNC (docs/MACOS.md). Unused on Linux. Its own layer, so
# adding it does not rebuild ros_gz.
RUN apt-get update \
    && apt-get install --yes --no-install-recommends xvfb x11vnc matchbox-window-manager \
    && rm -rf /var/lib/apt/lists/*

# The image user has the host user's ids, so files written to the mounted
# repository (workspace/, runs/) stay owned by them. A Mac user's group is
# usually staff (gid 20), which Ubuntu already has as dialout: reuse an
# existing group with that id instead of failing.
RUN (getent group "${USER_GID}" >/dev/null || groupadd --gid "${USER_GID}" "${USERNAME}") \
    && useradd \
        --uid "${USER_UID}" \
        --gid "${USER_GID}" \
        --create-home \
        --shell /bin/bash \
        "${USERNAME}" \
    && mkdir -p /arc /deps \
    && chown "${USERNAME}:${USER_GID}" /arc

USER ${USERNAME}
WORKDIR /arc
CMD ["bash"]
