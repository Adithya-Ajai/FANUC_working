import rclpy
from rclpy.node import Node
import numpy as np
from rclpy.signals import SignalHandlerOptions
from scipy.spatial.transform import Rotation as R  # For clean quaternion/euler math
from geometry_msgs.msg import Twist, PoseArray, PoseStamped
from tf2_ros import Buffer, TransformListener
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException

class MultiPointAPF(Node):
    def __init__(self):
        super().__init__('multi_point_apf_node')

        # --- Parameters ---
        self.goal_pos = np.array([0.4, 0.0, 0.5]) 
        # Initial Goal Orientation (Defaulting to identity/flat)
        self.goal_ori = R.from_euler('xyz', [0.0, 0.0, 0.0]) 
        
        self.k_att = 2.0      # Attractive gain (speed of pull to goal)
        self.k_rep = 1.0      # Repulsive gain (strength of the "push" from humans)
        self.k_ori = 1.5      # Orientation gain (speed of wrist rotation)
        
        self.d_safe = 0.35    # Influence radius in meters (35cm safety bubble)
        self.max_vel = 0.4    # Maximum Cartesian velocity (m/s) for safety
        self.max_omega = 0.5  # Maximum angular velocity (rad/s) for safety

        # --- State Variables ---
        self.human_joints = [] 
        
        # NEW: Memory for velocity smoothing (Low-Pass Filter)
        self.last_v = np.zeros(3)
        self.last_omega = np.zeros(3)
        self.alpha = 0.05     # Smoothing factor (0.01 = very sluggish, 1.0 = instant/jerky)

        # --- TF Setup ---
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # --- Publishers & Subscribers ---
        self.vel_pub = self.create_publisher(Twist, '/apf/cmd_vel', 10)
        self.pose_sub = self.create_subscription(PoseArray, '/human_pose', self.human_pose_cb, 10)
        self.goal_sub = self.create_subscription(PoseStamped, '/goal_pose', self.goal_cb, 10)

        # --- Control Loop ---
        self.timer = self.create_timer(0.02, self.control_loop)
        self.get_logger().info("6DOF (3-Translation APF + 3-Rotation) Brain with Smoothing is ONLINE.")

    def goal_cb(self, msg):
        """ Updates the current target coordinate AND orientation """
        # 1. Update Target Translation
        self.goal_pos = np.array([
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z
        ])
        
        # 2. Update Target Orientation (Quaternion -> Scipy Rotation Object)
        q = msg.pose.orientation
        self.goal_ori = R.from_quat([q.x, q.y, q.z, q.w])

    def human_pose_cb(self, msg):
        joints = []
        for pose in msg.poses:
            joints.append(np.array([pose.position.x, pose.position.y, pose.position.z]))
        self.human_joints = joints

    def get_robot_state(self):
        """ Gets current end-effector position AND orientation from TF """
        try:
            t = self.tf_buffer.lookup_transform('base_link', 'flange', rclpy.time.Time())
            
            # Position
            pos = np.array([
                t.transform.translation.x,
                t.transform.translation.y,
                t.transform.translation.z
            ])
            
            # Orientation (Quaternion -> Scipy Rotation Object)
            q = t.transform.rotation
            ori = R.from_quat([q.x, q.y, q.z, q.w])
            
            return pos, ori
        except (LookupException, ConnectivityException, ExtrapolationException):
            return None, None

    def control_loop(self):
        robot_pos, robot_ori = self.get_robot_state()
        if robot_pos is None or robot_ori is None:
            return 

        # ==========================================
        # TRANSLATION MATH (3DOF APF)
        # ==========================================
        
        # 1. Calculate Attractive Force
        f_att = self.k_att * (self.goal_pos - robot_pos)

        # 2. Calculate Repulsive Force 
        f_rep_total = np.zeros(3)
        for joint_pos in self.human_joints:
            diff_vec = robot_pos - joint_pos
            distance = np.linalg.norm(diff_vec)

            if 0.001 < distance < self.d_safe:
                magnitude = self.k_rep * (1.0 / distance - 1.0 / self.d_safe) * (1.0 / (distance**2))
                unit_vec = diff_vec / distance
                f_rep_total += magnitude * unit_vec

        # 3. Sum of Forces = Resultant Linear Velocity Vector
        v_res = f_att + f_rep_total

        # 4. Global Linear Velocity Limit
        v_mag = np.linalg.norm(v_res)
        if v_mag > self.max_vel:
            v_res = (v_res / v_mag) * self.max_vel

        # ==========================================
        # ORIENTATION MATH (3DOF Control)
        # ==========================================
        
        # 1. Convert current and goal to Euler angles (Roll, Pitch, Yaw)
        current_euler = robot_ori.as_euler('xyz', degrees=False)
        target_euler = self.goal_ori.as_euler('xyz', degrees=False)
        
        # 2. Calculate rotational error
        e_ori = target_euler - current_euler
        
        # 3. Wrap error to [-pi, pi] to ensure the robot takes the shortest rotation path
        e_ori = (e_ori + np.pi) % (2 * np.pi) - np.pi
        
        # 4. Calculate Desired Angular Velocity
        omega_res = self.k_ori * e_ori
        
        # 5. Global Angular Velocity Limit
        omega_mag = np.linalg.norm(omega_res)
        if omega_mag > self.max_omega:
            omega_res = (omega_res / omega_mag) * self.max_omega

        # ==========================================
        # VELOCITY SMOOTHING (LOW-PASS FILTER)
        # ==========================================
        
        # Blend the new desired velocity with the previous one to prevent jerk
        v_res = (self.alpha * v_res) + ((1.0 - self.alpha) * self.last_v)
        omega_res = (self.alpha * omega_res) + ((1.0 - self.alpha) * self.last_omega)

        # Save the filtered values for the next loop
        self.last_v = v_res
        self.last_omega = omega_res

        # ==========================================
        # PUBLISH COMMANDS
        # ==========================================
        
        twist_msg = Twist()
        
        # Linear (APF Dodging + Seeking)
        twist_msg.linear.x = float(v_res[0])
        twist_msg.linear.y = float(v_res[1])
        twist_msg.linear.z = float(v_res[2])
        
        # Angular (Orientation Seeking)
        twist_msg.angular.x = float(omega_res[0])
        twist_msg.angular.y = float(omega_res[1])
        twist_msg.angular.z = float(omega_res[2])

        self.vel_pub.publish(twist_msg)

# ==========================================
# SAFE SHUTDOWN HANDLING
# ==========================================
def main(args=None):
    # Tell ROS2 NOT to aggressively kill the context on Ctrl+C
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = MultiPointAPF()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        # The context is STILL ALIVE here, so logging and publishing will work!
        node.get_logger().warn("⚠️ APF Node Killed! Sending STOP command to Fanuc...")
        
        # 1. Create a completely empty Twist message
        stop_msg = Twist()
        stop_msg.linear.x = 0.0
        stop_msg.linear.y = 0.0
        stop_msg.linear.z = 0.0
        stop_msg.angular.x = 0.0
        stop_msg.angular.y = 0.0
        stop_msg.angular.z = 0.0
        
        # 2. Publish it to the bridge safely
        node.vel_pub.publish(stop_msg)
    finally:
        # 3. Cleanly destroy the node and shutdown ROS2 manually
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()