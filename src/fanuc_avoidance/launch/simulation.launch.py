from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 1. Robot State Publisher (The URDF)
        Node(package='robot_state_publisher', executable='robot_state_publisher', ...),
        
        # 2. Static TF (Camera is 1.5m away)
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['1.5', '0', '1.0', '0', '0', '0', 'base_link', 'camera_link']),
             
        # 3. RealSense Node
        Node(package='realsense2_camera', executable='realsense2_camera_node', ...),
        
        # 4. Your custom nodes
        Node(package='fanuc_avoidance', executable='perception_node.py'),
        Node(package='fanuc_avoidance', executable='task_manager_loop.py'),
    ])
