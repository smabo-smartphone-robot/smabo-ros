cmake_minimum_required(VERSION 3.8)
project(smabo_description)

find_package(ament_cmake REQUIRED)

# Install model / launch assets so other packages (nav2, moveit, bringup) and
# `xacro $(find smabo_description)/urdf/...` can locate them.
install(
  DIRECTORY urdf launch rviz meshes robots
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
