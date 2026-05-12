import rclpy
from rclpy.node import Node
import numpy as np
from rclpy.signals import SignalHandlerOptions
from scipy.spatial.transform import Rotation as R
from geometry_msgs.msg import Twist, PoseArray, PoseStamped
from tf2_ros import Buffer, TransformListener
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException

class MultiPointAPF(Node):
    def __init__(self):
        super().__init__('multi_point_apf_node')

        # --- Parameters ---
        self.goal_pos = None 
        self.goal_ori = None 
        
        self.k_att = 2.0      
        self.k_rep = 1.0      
        self.k_ori = 1.5      
        self.d_safe = 0.35    
        
        self.max_vel = 0.2    
        self.max_omega = 0.3  

        # NEW: Strict Acceleration Limits (Slew Rate Limiting)
        # This is the exact math to prevent Fanuc Limit 1,0
        self.max_lin_accel = 0.15 # m/s^2 (Maximum physical linear acceleration)
        self.max_ang_accel = 0.30 # rad/s^2 (Maximum physical angular acceleration)

        # --- State Variables ---
        self.human_joints = [] 
        
        # Memory for the Slew Limiter
        self.last_v = np.zeros(3)
        self.last_omega = np.zeros(3)

        # --- TF Setup ---
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # --- Publishers & Subscribers ---
        self.vel_pub = self.create_publisher(Twist, '/apf/cmd_vel', 10)
        self.pose_sub = self.create_subscription(PoseArray, '/human_pose', self.human_pose_cb, 10)
        self.goal_sub = self.create_subscription(PoseStamped, '/goal_pose', self.goal_cb, 10)

        # --- Control Loop ---
        self.timer_period = 0.02 # 50Hz
        self.timer = self.create_timer(self.timer_period, self.control_loop)
        self.get_logger().info("6DOF APF Brain (Constant Acceleration Slew) is ONLINE.")

    def goal_cb(self, msg):
        self.goal_pos = np.array([
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z
        ])
        q = msg.pose.orientation
        self.goal_ori = R.from_quat([q.x, q.y, q.z, q.w])

    def human_pose_cb(self, msg):
        joints = []
        for pose in msg.poses:
            joints.append(np.array([pose.position.x, pose.position.y, pose.position.z]))
        self.human_joints = joints

    def get_robot_state(self):
        try:
            t = self.tf_buffer.lookup_transform('base_link', 'flange', rclpy.time.Time())
            pos = np.array([
                t.transform.translation.x,
                t.transform.translation.y,
                t.transform.translation.z
            ])
            q = t.transform.rotation
            ori = R.from_quat([q.x, q.y, q.z, q.w])
            return pos, ori
        except (LookupException, ConnectivityException, ExtrapolationException):
            return None, None
      
    def control_loop(self):
        robot_pos, robot_ori = self.get_robot_state()
        if robot_pos is None or robot_ori is None:
            return 

        # 1. Soft Wake-up
        if self.goal_pos is None:
            self.goal_pos = robot_pos.copy()
            self.goal_ori = R.from_quat(robot_ori.as_quat()) 
            self.get_logger().info("First loop: Synced initial goal to current robot pose. Waiting for commands...")
            return 

        # 2. TRANSLATION MATH (3DOF APF)
        f_att = self.k_att * (self.goal_pos - robot_pos)

        f_rep_total = np.zeros(3)
        for joint_pos in self.human_joints:
            diff_vec = robot_pos - joint_pos
            distance = np.linalg.norm(diff_vec)
            if 0.001 < distance < self.d_safe:
                magnitude = self.k_rep * (1.0 / distance - 1.0 / self.d_safe) * (1.0 / (distance**2))
                unit_vec = diff_vec / distance
                f_rep_total += magnitude * unit_vec

        v_target = f_att + f_rep_total

        v_mag = np.linalg.norm(v_target)
        if v_mag > self.max_vel:
            v_target = (v_target / v_mag) * self.max_vel

        # 3. ORIENTATION MATH (Axis-Angle)
        error_rot = self.goal_ori * robot_ori.inv()
        e_ori = error_rot.as_rotvec() 
        
        omega_target = self.k_ori * e_ori
        
        omega_mag = np.linalg.norm(omega_target)
        if omega_mag > self.max_omega:
            omega_target = (omega_target / omega_mag) * self.max_omega

        # ==========================================
        # THE FIX: KINEMATIC SLEW RATE LIMITER
        # ==========================================
        # Linear Slew (Limits how fast the velocity can change per frame)
        v_error = v_target - self.last_v
        v_error_mag = np.linalg.norm(v_error)
        max_v_step = self.max_lin_accel * self.timer_period
        
        if v_error_mag > max_v_step:
            v_res = self.last_v + (v_error / v_error_mag) * max_v_step
        else:
            v_res = v_target
            
        # Angular Slew 
        omega_error = omega_target - self.last_omega
        omega_error_mag = np.linalg.norm(omega_error)
        max_omega_step = self.max_ang_accel * self.timer_period
        
        if omega_error_mag > max_omega_step:
            omega_res = self.last_omega + (omega_error / omega_error_mag) * max_omega_step
        else:
            omega_res = omega_target

        # Deadband: Stop micro-hunting and vibrating when reached
        if np.linalg.norm(v_res) < 0.001:
            v_res = np.zeros(3)
        if np.linalg.norm(omega_res) < 0.005:
            omega_res = np.zeros(3)

        self.last_v = v_res
        self.last_omega = omega_res

        # ==========================================
        # PUBLISH COMMANDS
        # ==========================================
        twist_msg = Twist()
        twist_msg.linear.x = float(v_res[0])
        twist_msg.linear.y = float(v_res[1])
        twist_msg.linear.z = float(v_res[2])
        twist_msg.angular.x = float(omega_res[0])
        twist_msg.angular.y = float(omega_res[1])
        twist_msg.angular.z = float(omega_res[2])

        self.vel_pub.publish(twist_msg)

# ==========================================
# SAFE SHUTDOWN HANDLING
# ==========================================
def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = MultiPointAPF()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().warn("⚠️ APF Node Killed! Sending STOP command to Fanuc...")
        stop_msg = Twist()
        stop_msg.linear.x = 0.0
        stop_msg.linear.y = 0.0
        stop_msg.linear.z = 0.0
        stop_msg.angular.x = 0.0
        stop_msg.angular.y = 0.0
        stop_msg.angular.z = 0.0
        node.vel_pub.publish(stop_msg)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
