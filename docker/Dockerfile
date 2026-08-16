FROM ros:humble-ros-base-jammy

ARG USERNAME=ros
ARG USER_UID
ARG USER_GID

SHELL ["/bin/bash", "-c"]

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update \
    && apt-get install --yes --no-install-recommends \
        build-essential \
        cmake \
        git \
        libavcodec-dev \
        libavformat-dev \
        libeigen3-dev \
        libgtk2.0-dev \
        libopencv-dev \
        libpcl-dev \
        libssl-dev \
        libswscale-dev \
        libusb-1.0-0-dev \
        libyaml-cpp-dev \
        pkg-config \
        python3-numpy \
        python3-vcstool \
        python3-yaml \
        ros-humble-cv-bridge \
        ros-humble-foxglove-bridge=3.4.3-2jammy.20260725.213251 \
        ros-humble-image-transport \
        ros-humble-message-filters \
        ros-humble-navigation2 \
        ros-humble-nav2-bringup \
        ros-humble-octomap-server \
        ros-humble-pcl-conversions \
        ros-humble-rosidl-default-generators \
        ros-humble-sensor-msgs-py \
        ros-humble-std-srvs \
        ros-humble-tf2-geometry-msgs \
        ros-humble-tf2-ros \
        ros-humble-visualization-msgs \
        usbutils \
    && rm -rf /var/lib/apt/lists/*

# Keep the optional local visualization tool in its own cached layer. RViz
# renders on the Jetson's X server; it is not required for headless operation.
RUN apt-get update \
    && apt-get install --yes --no-install-recommends \
        ros-humble-rviz2 \
    && rm -rf /var/lib/apt/lists/*

RUN groupadd --gid "${USER_GID}" "${USERNAME}" \
    && useradd \
        --uid "${USER_UID}" \
        --gid "${USER_GID}" \
        --create-home \
        --shell /bin/bash \
        "${USERNAME}" \
    && mkdir -p /workspace \
    && chown "${USERNAME}:${USERNAME}" /workspace

USER ${USERNAME}
WORKDIR /workspace

CMD ["bash"]
