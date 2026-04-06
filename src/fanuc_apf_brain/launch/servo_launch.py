import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import yaml

def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, 'r') as file:
            return yaml.safe_load(file)
    except FileNotFoundError:
        return None

def generate_launch_description():
    # 1. Get the Servo parameters we just created
    servo_yaml = load_yaml('fanuc_apf_brain', 'config/crx_servo.yaml')
    servo_params = {'moveit_servo': servo_yaml}

    # 2. Get the CRX Robot Kinematics and Limits from your existing Fanuc config
    kinematics_yaml = load_yaml('fanuc_moveit_config', 'config/kinematics.yaml')
    joint_limits_yaml = load_yaml('fanuc_moveit_config', 'config/joint_limits.yaml')

    # 3. Create the MoveIt Servo Node
    servo_node = Node(
        package='moveit_servo',
        executable='servo_node_main',
        output='screen',
        parameters=[
            servo_params,
            {'robot_description_kinematics': kinematics_yaml},
            {'robot_description_planning': joint_limits_yaml},
        ],
        # Servo needs to share the global robot description topic
        remappings=[
            ('/robot_description', '/robot_description'),
            ('/robot_description_semantic', '/robot_description_semantic')
        ]
    )

    return LaunchDescription([servo_node])
