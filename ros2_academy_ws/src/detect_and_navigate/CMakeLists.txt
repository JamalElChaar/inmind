cmake_minimum_required(VERSION 3.8)
project(detect_and_navigate)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ament_index_cpp)
find_package(academy_robot_navigation_msgs)
find_package(rclcpp_action REQUIRED)
find_package(nav_msgs REQUIRED)
include_directories(include)

set(dependencies rclcpp sensor_msgs rclcpp_action academy_robot_navigation_msgs behaviortree_cpp_v3)
set(navdeps rclcpp rclcpp_action nav_msgs geometry_msgs academy_robot_navigation_msgs)

add_library(${PROJECT_NAME} src/navigate_to_object.cpp src/detect_object.cpp)

add_library(navigate_to_object_server src/navigate_to_object_server.cpp)

ament_target_dependencies(${PROJECT_NAME} ${dependencies})
ament_target_dependencies(navigate_to_object_server ${navdeps})


add_executable(navigation_server src/main.cpp)
ament_target_dependencies(navigation_server rclcpp)
target_link_libraries(navigation_server navigate_to_object_server)

install(TARGETS
    navigation_server
    DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

# The following are to make the package importable into other packages, inspired by official rclcpp package's cmake list

target_include_directories(${PROJECT_NAME}
  PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME})

install(
  TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_libraries(${PROJECT_NAME})

ament_export_targets(${PROJECT_NAME})


ament_export_dependencies(${dependencies})
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
