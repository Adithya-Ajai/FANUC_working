cmake_minimum_required(VERSION 3.8)
project(fanuc_avoidance)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_servo REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# Compile the C++ Avoidance Engine
add_executable(avoidance_engine src/avoidance_engine.cpp)
ament_target_dependencies(avoidance_engine rclcpp geometry_msgs tf2 tf2_ros tf2_geometry_msgs)

# Install Python scripts and config files
ament_python_install_package(${PROJECT_NAME})

# FIX: Changed 'avoidance_engine_node' to 'avoidance_engine' to match line 12
install(TARGETS avoidance_engine DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/perception_node.py scripts/task_manager_loop.py DESTINATION lib/${PROJECT_NAME})

ament_package()
