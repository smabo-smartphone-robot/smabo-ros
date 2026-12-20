# smabo-ros, one image per container (see docker-compose.yml):
#
#   core  what runs for every robot: the bridge to smabo-app's hub, robot_state_publisher,
#         odometry, the camera, rosbridge and smabo-ros's own control screen (built from web/)
#   nav   Nav2 + SLAM (Cartographer / slam_toolbox) + AMCL      (robots with the mobile base)
#   plan  MoveIt2                                              (robots with the arm)
#
# nav and plan stay up; their stack_runner starts / stops Nav2 / MoveIt2 as the
# control screen asks (core's robot_manager), each on its own robot model.
# Build one target with e.g.
#   docker build -f docker/Dockerfile --target nav -t smabo-ros:humble-nav .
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

# --- what every container needs ---
FROM ros:humble AS base
SHELL ["/bin/bash", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-pip \
      python3-yaml \
      python3-tornado \
      python3-opencv \
      python3-numpy \
      ros-humble-rosbridge-suite \
      ros-humble-rosapi \
      ros-humble-robot-state-publisher \
      ros-humble-joint-state-publisher \
      ros-humble-xacro \
      ros-humble-topic-tools \
      ros-humble-tf2-ros \
      ros-humble-control-msgs \
      ros-humble-vision-msgs \
    && rm -rf /var/lib/apt/lists/*
ENV SMABO_WS=/opt/smabo_ws
# Fast DDS: UDPv4 only, no shared-memory transport (see docker/fastdds_udp.xml).
# The path is inside the repo, so the compose mount keeps it current.
ENV FASTRTPS_DEFAULT_PROFILES_FILE=${SMABO_WS}/src/smabo-ros/docker/fastdds_udp.xml
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]

# --- the smabo workspace, built once and copied into each image ---
# No package needs Nav2 or MoveIt to build (they are ament_cmake config packages
# or Python), so it builds here without them.
FROM base AS ws
WORKDIR ${SMABO_WS}
COPY . ${SMABO_WS}/src/smabo-ros
RUN source /opt/ros/humble/setup.bash && colcon build --symlink-install

# --- core ---
FROM base AS core
# aiortc: webrtc_camera_node terminates smabo-app's WebRTC video as a peer and
# republishes frames as native sensor_msgs/Image (camera bypasses rosbridge for
# real-time — see README / design.md). Pulls PyAV (ffmpeg) + pylibsrtp. The apt
# libs help the build on architectures without prebuilt wheels (e.g. ARM/RPi).
# zeroconf: the mdns node.
# nav2_msgs / moveit_msgs: rosbridge here carries the screen's Nav2 goals and MoveIt
# plans to the nav / plan containers, so it needs their message types.
# cryptography 51.0.1: aiortc's DTLS handshake gets no answer and no video comes (50.0.2 works).
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-nav2-msgs ros-humble-moveit-msgs \
      libsrtp2-dev libopus-dev libvpx-dev pkg-config \
    && rm -rf /var/lib/apt/lists/* \
    && python3 -m pip install --no-cache-dir aiortc 'cryptography<51' zeroconf
COPY --from=ws ${SMABO_WS} ${SMABO_WS}
# The screen, outside the source tree (docker-compose mounts the repo over src/)
COPY --from=ui /web/dist /opt/smabo_ui
WORKDIR ${SMABO_WS}
CMD ["ros2", "launch", "smabo_bringup", "bringup.launch.py"]

# --- nav ---
FROM base AS nav
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-navigation2 \
      ros-humble-nav2-bringup \
      ros-humble-slam-toolbox \
      ros-humble-cartographer-ros \
    && rm -rf /var/lib/apt/lists/*
COPY --from=ws ${SMABO_WS} ${SMABO_WS}
WORKDIR ${SMABO_WS}
# stack_runner starts / stops nav.launch.py as the control screen asks
CMD ["ros2", "run", "smabo_ros", "stack_runner", "--ros-args", "-p", "stack:=nav"]

# --- plan ---
FROM base AS plan
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-moveit \
    && rm -rf /var/lib/apt/lists/*
COPY --from=ws ${SMABO_WS} ${SMABO_WS}
WORKDIR ${SMABO_WS}
# stack_runner starts / stops plan.launch.py as the control screen asks
CMD ["ros2", "run", "smabo_ros", "stack_runner", "--ros-args", "-p", "stack:=plan"]
