cmake_minimum_required(VERSION 3.5)
project(academy_robot_common_msgs)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

set(msg_files
  "msg/Response.msg"
)

set(srv_files
  "srv/SetBool.srv"
  "srv/SetFloat32.srv"
  "srv/SetFloat64.srv"
  "srv/SetInt32.srv"
  "srv/SetString.srv"
  "srv/GrabPose.srv"
  "srv/SendPose.srv"
)

set(action_files
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  ${action_files}
  DEPENDENCIES
    builtin_interfaces
    geometry_msgs
  ADD_LINTER_TESTS
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
