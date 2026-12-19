cmake_minimum_required(VERSION 3.8)
project(smabo_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/WheelVel.msg"
  "msg/SpeechAudio.msg"
  "msg/SpeechText.msg"
  "srv/GetFile.srv"
  "srv/GetConfig.srv"
  "srv/SetConfig.srv"
  "action/Say.action"
  "action/SetExpression.action"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
