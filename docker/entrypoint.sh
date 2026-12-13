#!/usr/bin/env bash
# Source ROS + the smabo workspace, then exec the command (each image's CMD:
# bringup.launch.py, nav.launch.py or plan.launch.py).
set -e

source /opt/ros/humble/setup.bash

# Shared-memory segments left by Fast DDS from an earlier run of this container
# (nothing uses them now: see docker/fastdds_udp.xml). No node is running yet.
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true

# If the workspace is mounted but not yet built (live-edit mode), build it.
if [ ! -f "${SMABO_WS}/install/setup.bash" ]; then
  echo "[entrypoint] workspace not built; building ..."
  cd "${SMABO_WS}"
  colcon build --symlink-install
fi
source "${SMABO_WS}/install/setup.bash"

exec "$@"
