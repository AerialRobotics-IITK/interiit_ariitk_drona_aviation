# MagisV2 / Pluto swarm: ROS 2 Foxy + Gazebo Classic 11 (Ubuntu 20.04).
#
# Standalone image (the default target): the workspace is copied in and built, nothing to mount.
#   docker build -t magis .
#   docker run --rm -p 8080:8080 magis          -> open http://localhost:8080, press Start: the browser sends the
#                                                  webcam to the container (/real/camera/image_raw/compressed, /real/camera/camera_info)
#   docker run --rm -it -p 8080:8080 magis bash -> any other command (ros2 launch magis_bringup real.launch.py ...)
# The container never opens /dev/video*: the webcam always comes in through the page (camera_driver, mode browser).
#
# Dev image (make docker = --target dev): tools only; the Makefile mounts the workspace and builds it in place.
FROM osrf/ros:foxy-desktop AS dev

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

# ArUco camera tracking (aruco_detection): v4l2-ctl for the C920x UVC controls, checkerboard calibrator.
# OpenCV 4.2 with the aruco module is already in the image: do NOT pip-install opencv-contrib-python (it shadows the
# system cv2 that cv_bridge links against).
RUN apt-get update && apt-get install -y --no-install-recommends \
        v4l-utils \
        ros-foxy-camera-calibration \
    && rm -rf /var/lib/apt/lists/*

# Non-root user matching the host user, so files in the mounted workspace keep the right owner.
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

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]


# ---- standalone: workspace + SITL built into the image ------------------------------------------
FROM dev AS app

ARG USERNAME=magis
ENV MAGIS_WS=/opt/magis_ws
ENV MAGIS_FW=/opt/magis_ws/sim/MagisV2 \
    MAGIS_SITL_BIN=/opt/magis_ws/sim/MagisV2/Build/foxy/SITL/magis_sitl
WORKDIR /opt/magis_ws
COPY --chown=${USERNAME}:${USERNAME} swarm/ swarm/
COPY --chown=${USERNAME}:${USERNAME} control/ control/
COPY --chown=${USERNAME}:${USERNAME} localization/ localization/
COPY --chown=${USERNAME}:${USERNAME} safety/ safety/
COPY --chown=${USERNAME}:${USERNAME} sim/ sim/
COPY --chown=${USERNAME}:${USERNAME} config/ config/
COPY --chown=${USERNAME}:${USERNAME} docker/ docker/
RUN chown ${USERNAME}:${USERNAME} /opt/magis_ws
USER ${USERNAME}
SHELL ["/bin/bash", "-c"]
RUN source /opt/ros/foxy/setup.bash \
    && make -s -C sim/MagisV2 TARGET=SITL BUILD_DIR=/opt/magis_ws/sim/MagisV2/Build/foxy -j"$(nproc)" \
    && colcon build --base-paths swarm control localization safety sim/magis_gazebo sim/magis_sim config \
         --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf build log

# webcam page (camera_driver, mode browser); the real drones are reached over the network (MSP, TCP 23)
EXPOSE 8080
CMD ["ros2", "launch", "camera_driver", "camera_driver.launch.py", "mode:=browser"]
