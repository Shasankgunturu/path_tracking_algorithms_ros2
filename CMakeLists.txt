cmake_minimum_required(VERSION 3.8)
project(simple_controllers)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# Include directories
include_directories(include)

# Create waypoint loader library
add_library(waypoint_loader src/waypoint_loader.cpp)
ament_target_dependencies(waypoint_loader rclcpp)

# Create base controller library
add_library(base_controller src/base_controller.cpp)
ament_target_dependencies(base_controller
  rclcpp
  geometry_msgs
  nav_msgs
  tf2
  tf2_geometry_msgs
)
target_link_libraries(base_controller waypoint_loader)

# Create Stanley controller library
add_library(stanley_controller src/stanley_controller.cpp)
ament_target_dependencies(stanley_controller rclcpp)
target_link_libraries(stanley_controller base_controller)

# Create Pure Pursuit controller library
add_library(pure_pursuit_controller src/pure_pursuit_controller.cpp)
ament_target_dependencies(pure_pursuit_controller rclcpp)
target_link_libraries(pure_pursuit_controller base_controller)

# Create Stanley node executable
add_executable(stanley_node src/stanley_node.cpp)
ament_target_dependencies(stanley_node rclcpp)
target_link_libraries(stanley_node stanley_controller)

# Create Pure Pursuit node executable
add_executable(pure_pursuit_node src/pure_pursuit_node.cpp)
ament_target_dependencies(pure_pursuit_node rclcpp)
target_link_libraries(pure_pursuit_node pure_pursuit_controller)

# Create Path Recorder library and node
add_library(path_recorder src/path_recorder.cpp)
ament_target_dependencies(path_recorder
  rclcpp
  nav_msgs
  geometry_msgs
  tf2
  tf2_geometry_msgs
)

add_executable(path_recorder_node src/path_recorder_node.cpp)
ament_target_dependencies(path_recorder_node rclcpp)
target_link_libraries(path_recorder_node path_recorder)

# Install executables
install(TARGETS
  stanley_node
  pure_pursuit_node
  path_recorder_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install header files
install(DIRECTORY include/
  DESTINATION include/
)

# Install launch files
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch/
)

# Install scripts
install(PROGRAMS scripts/plot_trajectory.py
  DESTINATION lib/${PROJECT_NAME}
)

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
