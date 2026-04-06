cmake_minimum_required(VERSION 3.8)
project(fanuc_apf_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# MoveIt 2 Dependencies
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)

# Executable
add_executable(vel_to_pos_streamer src/vel_to_pos_streamer.cpp)
target_include_directories(vel_to_pos_streamer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
)

# Link dependencies
ament_target_dependencies(vel_to_pos_streamer
  rclcpp
  geometry_msgs
  sensor_msgs
  trajectory_msgs
  moveit_core
  moveit_ros_planning
)

# Install executable
install(TARGETS
  vel_to_pos_streamer
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
