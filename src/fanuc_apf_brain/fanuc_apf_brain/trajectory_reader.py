import rclpy
from rclpy.node import Node
import numpy as np
import os
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from scipy.spatial.transform import Rotation as R
from tf2_ros import Buffer, TransformListener
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException

class TrajectoryReader(Node):
    def __init__(self):
        super().__init__('trajectory_reader_node')

        try:
            pkg_share_path = get_package_share_directory('fanuc_apf_brain')
            self.file_path = os.path.join(pkg_share_path, 'trajectory', 'trajectory.txt')
        except Exception as e:
            self.get_logger().error(f"Could not find package share directory: {e}")
            self.file_path = "trajectory/trajectory.txt"

        self.waypoints = self.load_trajectory_file()
        self.current_wp_index = 0
        self.arrival_tolerance = 0.05  # 5cm arrival radius

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)

        self.timer = self.create_timer(0.1, self.publish_and_check_goal)
        
        if self.waypoints:
            self.get_logger().info(f"Loaded {len(self.waypoints)} waypoints. DIRECT XYZ-WPR CONTROL ENABLED.")
        else:
            self.get_logger().error(f"Trajectory file is empty or missing at {self.file_path}")

    def load_trajectory_file(self):
        waypoints = []
        if not os.path.exists(self.file_path):
            return waypoints

        try:
            with open(self.file_path, 'r') as file:
                for line in file:
                    line = line.strip()
                    if line and not line.startswith('#'):
                        parts = line.split(',')
                        # NOW EXPECTING 6 VALUES: X, Y, Z, W, P, R
                        if len(parts) >= 6:
                            try:
                                wp = np.array([
                                    float(parts[0]), float(parts[1]), float(parts[2]), # X, Y, Z (meters)
                                    float(parts[3]), float(parts[4]), float(parts[5])  # W, P, R (degrees)
                                ])
                                waypoints.append(wp)
                            except ValueError:
                                self.get_logger().warn(f"Skipping malformed line: {line}")
                        else:
                            self.get_logger().warn(f"Line missing WPR data, skipping: {line}")
        except Exception as e:
            self.get_logger().error(f"Error reading trajectory file: {e}")
        
        return waypoints

    def get_robot_position(self):
        try:
            t = self.tf_buffer.lookup_transform('base_link', 'flange', rclpy.time.Time())
            return np.array([
                t.transform.translation.x,
                t.transform.translation.y,
                t.transform.translation.z
            ])
        except (LookupException, ConnectivityException, ExtrapolationException):
            return None

    def publish_and_check_goal(self):
        if not self.waypoints:
            return

        active_wp = self.waypoints[self.current_wp_index]
        
        # 1. Extract XYZ (Position) and WPR (Orientation in Degrees)
        target_xyz = active_wp[0:3]
        target_wpr_degrees = active_wp[3:6]
        
        # 2. Convert Fanuc WPR (Degrees) to ROS2 Quaternion
        # Fanuc W=RotX, P=RotY, R=RotZ
        quat = R.from_euler('xyz', target_wpr_degrees, degrees=True).as_quat()

        # 3. Publish Message
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        
        msg.pose.position.x = float(target_xyz[0])
        msg.pose.position.y = float(target_xyz[1])
        msg.pose.position.z = float(target_xyz[2])
        
        msg.pose.orientation.x = float(quat[0])
        msg.pose.orientation.y = float(quat[1])
        msg.pose.orientation.z = float(quat[2])
        msg.pose.orientation.w = float(quat[3])
        
        self.goal_pub.publish(msg)

        # 4. Check Arrival (Only checks X,Y,Z arrival to trigger the next point)
        robot_pos = self.get_robot_position()
        if robot_pos is not None:
            distance_to_goal = np.linalg.norm(target_xyz - robot_pos)
            
            if distance_to_goal < self.arrival_tolerance:
                self.get_logger().info(f"--- Arrived at Waypoint {self.current_wp_index} ---")
                self.current_wp_index = (self.current_wp_index + 1) % len(self.waypoints)
                
                next_wp = self.waypoints[self.current_wp_index]
                self.get_logger().info(f"Switching to Waypoint {self.current_wp_index}: XYZ={next_wp[0:3]}, WPR={next_wp[3:6]}")

def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryReader()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
