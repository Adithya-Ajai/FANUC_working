import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # Dynamically find the path to the fanuc_avoidance package
    pkg_fanuc_avoidance = get_package_share_directory('fanuc_avoidance')
    
    # Construct the absolute path to the text file
    trajectory_file = os.path.join(pkg_fanuc_avoidance, 'config', 'trajectory.txt')

    return LaunchDescription([
        # 1. Robot State Publisher (Assuming URDF is handled here or in the servo launch)
        # Node(package='robot_state_publisher', executable='robot_state_publisher', ...),
        
        # 2. Static TF for Camera
        Node(
            package='tf2_ros', 
            executable='static_transform_publisher',
            arguments=['1.5', '0', '1.0', '0', '0', '0', 'base_link', 'camera_link']
        ),
            
        # 3. RealSense Node
        # Node(package='realsense2_camera', executable='realsense2_camera_node', ...),
        
        # 4. Perception Node (Generates the /human_skeleton/wrist data)
        Node(
            package='fanuc_avoidance', 
            executable='perception_node.py',
            name='perception_node'
        ),
        
        # 5. The new C++ APF Control Engine
        Node(
            package='fanuc_avoidance', 
            executable='avoidance_engine',  # This must match your CMakeLists add_executable name
            name='avoidance_engine',
            output='screen',
            parameters=[
                {'trajectory_file_path': trajectory_file}
            ]
        ),
    ])
