# smabo-ros, one image per container (see docker-compose.yml):
#
#   core  what runs for every robot: the bridge to smabo-app's server, robot_state_publisher,
#         odometry, the camera, rosbridge and smabo-ros's own control screen (built from web/)
#   nav   Nav2 + SLAM (Cartographer / slam_toolbox) + AMCL      (robots with the mobile base)
#   plan  MoveIt2                                              (robots with the arm)
#
# nav and plan stay up; their stack_runner starts / stops Nav2 / MoveIt2 as the
# control screen asks (core's robot_manager), each on its own robot model.
# Build one target with e.g.
#   docker build -f docker/Dockerfile --target nav -t smabo-ros:jazzy-nav .
#
# ros:jazzy (ros-base) is published for amd64 and arm64, so on an Apple Silicon
# Mac / Raspberry Pi the stack runs natively. (osrf/ros:jazzy-desktop is amd64
# only: under emulation Nav2 + rosbridge could not keep up and the whole graph
# stalled for seconds at a time.) Nothing here needs the desktop GUI tools.
#
# What each package needs is in its package.xml; rosdep installs it.

# --- smabo-ros's control screen (web/): built here, served by ui_server from /opt/smabo_ui ---
FROM node:22-slim AS ui
WORKDIR /web
COPY web/package.json web/package-lock.json ./
RUN npm ci --no-audit --no-fund
COPY web/ ./
RUN npm test && npm run build

# --- only the package.xml files, so that editing code does not install everything again ---
FROM ros:jazzy AS manifests
COPY . /src
RUN mkdir /manifests && cd /src && cp --parents */package.xml /manifests

# --- what every container needs ---
FROM ros:jazzy AS base
SHELL ["/bin/bash", "-c"]
# `deps <package>...`: install what their package.xml files ask for. Left out: smabo's other
# packages (copied in below, each image with what it runs) and the desktop GUI tool.
COPY docker/deps.sh /usr/local/bin/deps
RUN chmod +x /usr/local/bin/deps
COPY --from=manifests /manifests /manifests
RUN deps smabo_interfaces smabo_description smabo_ros_bridge smabo_ros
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
RUN source /opt/ros/jazzy/setup.bash && colcon build --symlink-install

# --- core ---
FROM base AS core
COPY --from=ws ${SMABO_WS} ${SMABO_WS}
# The screen, outside the source tree (docker-compose mounts the repo over src/)
COPY --from=ui /web/dist /opt/smabo_ui
WORKDIR ${SMABO_WS}
CMD ["ros2", "launch", "smabo_bringup", "bringup.launch.py"]

# --- nav ---
FROM base AS nav
RUN deps smabo_navigation
COPY --from=ws ${SMABO_WS} ${SMABO_WS}
WORKDIR ${SMABO_WS}
# stack_runner starts / stops nav.launch.py as the control screen asks
CMD ["ros2", "run", "smabo_ros", "stack_runner", "--ros-args", "-p", "stack:=nav"]

# --- plan ---
FROM base AS plan
RUN deps smabo_moveit_config
COPY --from=ws ${SMABO_WS} ${SMABO_WS}
WORKDIR ${SMABO_WS}
# stack_runner starts / stops plan.launch.py as the control screen asks
CMD ["ros2", "run", "smabo_ros", "stack_runner", "--ros-args", "-p", "stack:=plan"]
