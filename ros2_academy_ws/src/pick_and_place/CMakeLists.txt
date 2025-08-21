cmake_minimum_required(VERSION 3.8)
project(pick_and_place)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(academy_robot_common_msgs REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(geometric_shapes REQUIRED)
set(dependencies academy_robot_common_msgs rclcpp moveit_ros_planning_interface moveit_msgs tf2 tf2_geometry_msgs std_srvs geometry_msgs) 

include_directories(include)
add_library(pick_and_place_node src/pick_and_place_node.cpp)
ament_target_dependencies(pick_and_place_node geometric_shapes ${dependencies})

add_library(${PROJECT_NAME} src/pick_and_place_client.cpp)
ament_target_dependencies(${PROJECT_NAME} behaviortree_cpp_v3 rclcpp geometry_msgs academy_robot_common_msgs)

add_executable(main src/pick_and_place_exec.cpp)
ament_target_dependencies(main ${dependencies})

add_executable(caller src/caller.cpp)
ament_target_dependencies(caller rclcpp geometry_msgs academy_robot_common_msgs)
target_link_libraries(main pick_and_place_node)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(TARGETS main caller DESTINATION lib/${PROJECT_NAME})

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


ament_export_dependencies(behaviortree_cpp_v3 rclcpp geometry_msgs academy_robot_common_msgs)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
