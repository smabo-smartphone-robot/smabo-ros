#!/usr/bin/env bash
# Install what the package.xml files of the named smabo packages ask for (Dockerfile).
set -euo pipefail
cd /manifests
smabo="$(ls)"
echo 'APT::Install-Recommends "false";' > /etc/apt/apt.conf.d/99-no-recommends
apt-get update
rosdep update --rosdistro "$ROS_DISTRO"
# without the dependencies of the tests; smabo's own packages are not in apt
rosdep install --rosdistro "$ROS_DISTRO" -y --from-paths "$@" \
  -t buildtool -t build -t build_export -t buildtool_export -t exec \
  --skip-keys "$(echo $smabo) joint_state_publisher_gui"
rm -rf /var/lib/apt/lists/*
