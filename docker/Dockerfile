# Dev image for kinova_scan_paths: ROS 2 Jazzy + Gazebo Harmonic + ros2_kortex (sim and real robot).
# The package itself is NOT copied in: docker/run.sh mounts the repo at /ws/src/kinova_scan_paths.
FROM osrf/ros:jazzy-desktop

ARG KORTEX_REF=462dab9aa4732d733be55e1846530dd920c7c7d3
ARG USERNAME=dev
ARG USER_UID=1000
ARG USER_GID=1000

ENV DEBIAN_FRONTEND=noninteractive \
    NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=all \
    QT_X11_NO_MITSHM=1

# Everything the README and the tools need, plus the D435i driver for real-robot mode.
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-gz-ros2-control \
      ros-jazzy-ros2-controllers ros-jazzy-xacro ros-jazzy-robot-state-publisher \
      ros-jazzy-rosbag2-storage-mcap ros-jazzy-realsense2-camera \
      python3-numpy python3-scipy python3-yaml python3-matplotlib python3-pil \
      python3-colcon-common-extensions python3-rosdep git sudo less nano \
    && rm -rf /var/lib/apt/lists/*

# ros2_kortex from source, pinned (kortex_driver/kortex_bringup are not released as apt packages for Jazzy).
# kortex_driver downloads the Kinova binary API from artifactory.kinovaapps.com during this build.
RUN mkdir -p /opt/kortex_ws/src && cd /opt/kortex_ws/src \
    && git clone https://github.com/Kinovarobotics/ros2_kortex.git \
    && cd ros2_kortex && git checkout ${KORTEX_REF} && rm -rf .git

# Install dependencies of ros2_kortex and of this package (only its package.xml is needed for that).
COPY kinova_scan_paths/package.xml /tmp/deps/kinova_scan_paths/package.xml
RUN apt-get update \
    && (rosdep init 2>/dev/null || true) && rosdep update --rosdistro jazzy \
    && rosdep install -y --rosdistro jazzy --ignore-src \
         --from-paths /opt/kortex_ws/src /tmp/deps \
         --skip-keys "kortex_description" \
    && rm -rf /var/lib/apt/lists/* /tmp/deps

RUN . /opt/ros/jazzy/setup.sh && cd /opt/kortex_ws \
    && colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release \
         --packages-up-to kortex_description kortex_driver kortex_bringup \
    && rm -rf build log

# Terminal with split panes (start it inside the container with: terminator &).
RUN apt-get update && apt-get install -y --no-install-recommends terminator dbus-x11 \
    && rm -rf /var/lib/apt/lists/*

# Non-root user matching the host user, so files written to the mounted repo / scan_data are yours.
# -l: no lastlog entry (large UIDs otherwise create a huge sparse file).
RUN (getent group ${USER_GID} || groupadd -g ${USER_GID} ${USERNAME}) \
    && useradd -l -m -u ${USER_UID} -g ${USER_GID} -s /bin/bash ${USERNAME} \
    && usermod -aG video,dialout,plugdev ${USERNAME} \
    && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
    && mkdir -p /ws/src /home/${USERNAME}/scan_data \
    && chown -R ${USER_UID}:${USER_GID} /ws /home/${USERNAME}/scan_data

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh \
    && echo 'source /entrypoint.sh --source-only' >> /etc/bash.bashrc

USER ${USERNAME}
WORKDIR /ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
