# MagisV2 simulation environment: ROS 2 Foxy + Gazebo Classic 11 (Ubuntu 20.04).
#
# Built and run by the workspace Makefile (make docker / make dev / make sim).
FROM osrf/ros:foxy-desktop

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-foxy-gazebo-ros-pkgs \
        ros-foxy-xacro \
        python3-colcon-common-extensions \
        python3-vcstool \
        python3-pip \
        build-essential cmake git make gdb sudo less nano \
        iproute2 netcat-openbsd \
        mesa-utils \
    && rm -rf /var/lib/apt/lists/*

# keyboard teleop of pluto_ros2_package (plutoserver keyCommand) uses pynput (X11 backend)
RUN pip3 install --no-cache-dir pynput

# ArUco camera tracking (magis_aruco): v4l2-ctl for the C920x UVC controls, checkerboard calibrator.
# OpenCV 4.2 with the aruco module is already in the image: do NOT pip-install opencv-contrib-python (it shadows the
# system cv2 that cv_bridge links against).
RUN apt-get update && apt-get install -y --no-install-recommends \
        v4l-utils \
        ros-foxy-camera-calibration \
    && rm -rf /var/lib/apt/lists/*

# Non-root user matching the host user, so files in the mounted workspace keep
# the right owner.
ARG USERNAME=magis
ARG USER_UID=1000
ARG USER_GID=1000
RUN groupadd --gid ${USER_GID} ${USERNAME} \
    && useradd --uid ${USER_UID} --gid ${USER_GID} -m -s /bin/bash ${USERNAME} \
    && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
    && chmod 0440 /etc/sudoers.d/${USERNAME}

# NVIDIA GPU rendering when run with --gpus all (harmless otherwise).
ENV NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=all

COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
