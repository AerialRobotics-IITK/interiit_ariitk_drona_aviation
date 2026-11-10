# MagisV2 simulation + real-drone environment, ONE image:
#   Ubuntu 22.04, ROS 2 Humble, Gazebo Classic 11, and (WITH_ISAAC=1, the default)
#   Isaac ROS 3.2 AprilTag + the Intel RealSense D435i driver on top of CUDA 12.6.
#
# Built and run by the workspace Makefile (make docker / make dev / make sim_without_cam / make sim_with_camera).
#
#   make docker               full image (needs an NVIDIA GPU only to RUN the Isaac part)
#   make docker WITH_ISAAC=0  sim-only image: plain ubuntu:22.04, no CUDA, no Isaac, no RealSense (~3 GB)
#
# Isaac ROS 3.2 is built for ROS 2 Humble on Ubuntu 22.04 and CUDA 12.6, hence this base.
ARG BASE_IMAGE=nvidia/cuda:12.6.3-devel-ubuntu22.04
FROM ${BASE_IMAGE}

ARG WITH_ISAAC=1
ENV DEBIAN_FRONTEND=noninteractive \
    LANG=en_US.UTF-8 \
    LC_ALL=en_US.UTF-8 \
    ROS_DISTRO=humble

# --- ROS 2 Humble --------------------------------------------------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
        locales curl gnupg ca-certificates lsb-release software-properties-common \
    && locale-gen en_US en_US.UTF-8 && update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8 \
    && add-apt-repository -y universe \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" \
        > /etc/apt/sources.list.d/ros2.list \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-desktop \
        ros-humble-gazebo-ros-pkgs \
        ros-humble-xacro \
        ros-humble-tf2-ros \
        ros-humble-tf2-tools \
        ros-humble-rqt-image-view \
        python3-colcon-common-extensions \
        python3-vcstool \
        python3-rosdep \
        python3-pip \
        python3-numpy \
        python3-pil \
        python3-matplotlib \
        build-essential cmake git make gdb sudo less nano \
        iproute2 netcat-openbsd usbutils \
        mesa-utils \
    && rm -rf /var/lib/apt/lists/*

# keyboard teleop of pluto_ros2_package (plutoserver keyCommand) uses pynput (X11 backend)
RUN pip3 install --no-cache-dir pynput

# --- Isaac ROS 3.2 (AprilTag) + RealSense driver -------------------------------------------------
# Isaac ROS 3.2 = component release-3.0 of the Isaac apt repo (packages 3.2.x). Only the AprilTag
# pipeline is installed (not isaac_ros_examples: it drags in the whole DNN stack).
# VPI 3 (libnvvpi3) comes from NVIDIA's x86_64 repo and is NOT a declared dependency of the Isaac debs:
# without it the RectifyNode and AprilTagNode plugins fail to load ("libnvvpi.so.3: cannot open shared object file").
RUN if [ "${WITH_ISAAC}" = "1" ]; then \
        curl -fsSL --retry 5 --retry-delay 4 --retry-all-errors https://isaac.download.nvidia.com/isaac-ros/repos.key | gpg --dearmor -o /usr/share/keyrings/isaac-ros.gpg \
        && echo "deb [signed-by=/usr/share/keyrings/isaac-ros.gpg] https://isaac.download.nvidia.com/isaac-ros/release-3 jammy release-3.0" \
            > /etc/apt/sources.list.d/isaac-ros.list \
        && curl -fsSL --retry 5 --retry-delay 4 --retry-all-errors https://repo.download.nvidia.com/jetson/jetson-ota-public.asc | gpg --dearmor -o /usr/share/keyrings/nvidia-jetson.gpg \
        && echo "deb [signed-by=/usr/share/keyrings/nvidia-jetson.gpg] https://repo.download.nvidia.com/jetson/x86_64/jammy r36.4 main" \
            > /etc/apt/sources.list.d/nvidia-jetson.list \
        && apt-get update && apt-get install -y --no-install-recommends \
            libnvvpi3 \
            ros-humble-isaac-ros-apriltag \
            ros-humble-isaac-ros-apriltag-interfaces \
            ros-humble-isaac-ros-image-proc \
            ros-humble-realsense2-camera \
            ros-humble-librealsense2 \
        && rm -rf /var/lib/apt/lists/*; \
    fi

# Non-root user matching the host user, so files in the mounted workspace keep
# the right owner. video / plugdev: the RealSense (USB) and the cameras.
ARG USERNAME=magis
ARG USER_UID=1000
ARG USER_GID=1000
RUN (getent group ${USER_GID} >/dev/null || groupadd --gid ${USER_GID} ${USERNAME}) \
    && useradd --uid ${USER_UID} --gid ${USER_GID} -m -s /bin/bash ${USERNAME} \
    && usermod -aG video,plugdev,dialout ${USERNAME} \
    && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
    && chmod 0440 /etc/sudoers.d/${USERNAME}

# NVIDIA GPU (rendering and CUDA) when run with --gpus all (harmless otherwise).
ENV NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=all

COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
