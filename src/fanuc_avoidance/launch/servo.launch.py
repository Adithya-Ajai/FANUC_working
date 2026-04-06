import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    # 1. Precise Paths
    srdf_path = '/home/wh0p3/ws_fanuc/src/fanuc_driver/fanuc_moveit_config/srdf/crx10ia_l.srdf'
    urdf_path = '/home/wh0p3/ws_fanuc/src/fanuc_driver/fanuc_hardware_interface/robot/crx10ia_l.urdf.xacro'
    
    # 2. Process Robot Description (URDF)
    robot_description = {'robot_description': ParameterValue(
        Command(['xacro ', urdf_path, ' use_mock:=true', ' robot_ip:=127.0.0.1']), value_type=str)}

    # 3. Read Semantic Description (SRDF)
    with open(srdf_path, 'r') as f:
        semantic_content = f.read()
    robot_description_semantic = {'robot_description_semantic': semantic_content}

    # 4. The COMPLETE Servo Configuration (UPDATED FOR POSITION CONTROL)
    servo_params = {
        'moveit_servo': {
            'move_group_name': 'manipulator',
            'use_sim_time': False,
            
            'is_primary_planning_scene_monitor': True,
            'ee_frame_name': 'flange',
            'robot_link_command_frame': 'base_link',
            'planning_frame': 'base_link',
            
            'cartesian_command_in_topic': '~/delta_twist_cmds',
            'joint_command_in_topic': '~/delta_joint_cmds',
            'status_topic': '~/status',
            
            # --- THE FIX: Point to the Position Controller ---
            'command_out_topic': '/forward_position_controller/commands',
            'command_out_type': 'std_msgs/Float64MultiArray',
            
            # --- THE FIX: Force MoveIt to calculate positions ---
            'publish_joint_positions': True,
            'publish_joint_velocities': False,
            'publish_joint_accelerations': False,
            # ---------------------------------------------------------

            'publish_period': 0.008,
            'incoming_command_timeout': 0.1,
            'check_collisions': False,
            'collision_check_rate': 10.0,
            'self_collision_proximity_threshold': 0.01,
            'scene_collision_proximity_threshold': 0.05,
	    'drifting_master_frame': 'base_link',
   	    'joint_topic_timeout': 10.0,
        }
    }

    # 5. Define the Node
    servo_node = Node(
        package='moveit_servo',
        executable='servo_node_main',
        name='moveit_servo',
        parameters=[
            robot_description,
            robot_description_semantic,
            servo_params
        ],
        output='screen',
    )

    return LaunchDescription([servo_node])
