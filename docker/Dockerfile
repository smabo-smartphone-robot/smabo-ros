# smabo-ros ROS 2 environment: the bridge to smabo-app's hub, rosbridge and
# smabo-ros's own control screen (Navigation / Motion Plan, built from web/), Nav2,
# MoveIt2 and the smabo workspace.
# Nothing from the earlier Python server is needed any more (it is archived).
#
# ros:humble (ros-base) is published for amd64 and arm64, so on an Apple Silicon
# Mac / Raspberry Pi the stack runs natively. (osrf/ros:humble-desktop is amd64
# only: under emulation Nav2 + rosbridge could not keep up and the whole graph
# stalled for seconds at a time.) Nothing here needs the desktop GUI tools.
# --- smabo-ros's control screen (web/): built here, served by ui_server from /opt/smabo_ui ---
FROM node:22-slim AS ui
WORKDIR /web
COPY web/package.json ./
RUN npm install --no-audit --no-fund
COPY web/ ./
RUN npm test && npm run build

FROM ros:humble

SHELL ["/bin/bash", "-c"]

# --- ROS dependencies (Nav2, MoveIt2, rosbridge, SLAM, model tooling) ---
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-pip \
      python3-opencv \
      python3-numpy \
      ros-humble-rosbridge-suite \
      ros-humble-rosapi \
      ros-humble-navigation2 \
      ros-humble-nav2-bringup \
      ros-humble-slam-toolbox \
      ros-humble-cartographer-ros \
      ros-humble-moveit \
      ros-humble-robot-state-publisher \
      ros-humble-joint-state-publisher \
      ros-humble-joint-state-publisher-gui \
      ros-humble-xacro \
      ros-humble-topic-tools \
      ros-humble-audio-common-msgs \
      ros-humble-vision-msgs \
    && rm -rf /var/lib/apt/lists/*

# aiortc: webrtc_camera_node terminates smabo-app's WebRTC video as a peer and
# republishes frames as native sensor_msgs/Image (camera bypasses rosbridge for
# real-time — see README / design.md). Pulls PyAV (ffmpeg) + pylibsrtp. The apt
# libs help the build on architectures without prebuilt wheels (e.g. ARM/RPi).
RUN apt-get update && apt-get install -y --no-install-recommends \
      libsrtp2-dev libopus-dev libvpx-dev pkg-config \
    && rm -rf /var/lib/apt/lists/* \
    && python3 -m pip install --no-cache-dir aiortc zeroconf

# OpenVINS (visual-inertial odometry: phone camera + IMU -> odom). GPL-3.0, so
# it is not part of this repository: it is fetched from upstream at build time,
# built unmodified in its own workspace (/opt/ov_ws) and run as a separate ROS 2
# node (ov_msckf run_subscribe_msckf); smabo talks to it over topics only.
# Built before the smabo workspace so that editing smabo does not rebuild it.
# One package and two compilers at a time: ov_msckf needs ~2 GB per compiler.
ARG OPENVINS_COMMIT=69488123ed9362dd44b6f28e7f4680abbff1442b
RUN apt-get update && apt-get install -y --no-install-recommends \
      git libceres-dev libopencv-contrib-dev libboost-all-dev libeigen3-dev \
      ros-humble-cv-bridge ros-humble-image-transport ros-humble-tf2-geometry-msgs \
    && rm -rf /var/lib/apt/lists/* \
    && mkdir -p /opt/ov_ws/src && cd /opt/ov_ws/src \
    && git clone https://github.com/rpng/open_vins.git \
    && cd open_vins && git checkout ${OPENVINS_COMMIT} \
    && cd /opt/ov_ws && source /opt/ros/humble/setup.bash \
    && MAKEFLAGS=-j2 colcon build --executor sequential --packages-select ov_core ov_init ov_msckf \
         --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf build log

# --- workspace layout ---
# Build context is this repo (see docker-compose.yml: context: .).
ENV SMABO_WS=/opt/smabo_ws
WORKDIR ${SMABO_WS}

# smabo-ros sources -> colcon src (directory keeps the repository's current name)
COPY . ${SMABO_WS}/src/smabo-ros
RUN source /opt/ros/humble/setup.bash \
    && rosdep update \
    && rosdep install --from-paths src --ignore-src -r -y || true \
    && colcon build --symlink-install

# The screen, outside the source tree (docker-compose mounts the repo over src/)
COPY --from=ui /web/dist /opt/smabo_ui

# Fast DDS: UDPv4 only, no shared-memory transport (see docker/fastdds_udp.xml).
# The path is inside the repo, so the compose mount keeps it current.
ENV FASTRTPS_DEFAULT_PROFILES_FILE=${SMABO_WS}/src/smabo-ros/docker/fastdds_udp.xml

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "smabo_bringup", "bringup.launch.py"]
