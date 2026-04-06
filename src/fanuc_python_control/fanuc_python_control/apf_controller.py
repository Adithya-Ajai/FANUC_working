import rclpy
from rclpy.node import Node
import numpy as np
import pinocchio as pin

# ROS 2 Messages & Tools
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Point, Twist
from tf2_ros import Buffer, TransformListener
from tf2_geometry_msgs import do_transform_point
import tf_transformations

class APFReactiveController(Node):
    def __init__(self):
        super().__init__('apf_reactive_controller')

        # --- 1. TF Listener (For the Angled Bird's-Eye View) ---
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # --- 2. Subscribers ---
        self.create_subscription(JointState, '/joint_states', self.joint_cb, 10)
        self.create_subscription(Twist, '/vla/target_twist', self.vla_cb, 10)
        self.create_subscription(Point, '/realsense/limb_point', self.obstacle_cb, 10)

        # --- 3. Publisher ---
        self.cmd_pub = self.create_publisher(
            JointTrajectory, 
            '/joint_trajectory_controller/joint_trajectory', 
            10
        )
        
        self.joint_names = ['J1', 'J2', 'J3', 'J4', 'J5', 'J6'] #

        # --- 4. State Variables ---
        self.q_current = []                
        self.v_attract = np.zeros(6)       
        self.obstacle_raw = None 
        self.obstacle_world = None 
        self.last_vla_time = self.get_clock().now()

        # --- 5. Pinocchio Setup ---
        urdf_path = '/home/wh0p3/ws_fanuc/src/fanuc_driver/fanuc_hardware_interface/robot/crx10ia_l_flat.urdf' #
        
        try:
            self.model = pin.buildModelFromUrdf(urdf_path)
            self.data = self.model.createData()
            self.get_logger().info("Pinocchio Ready: Avoidance + Task execution active.")
        except Exception as e:
            self.get_logger().error(f"URDF Load Error: {e}")
            raise

        self.ee_frame_id = self.model.getFrameId('flange') #
        self.elbow_frame_id = self.model.getFrameId('J3_link') #

        # --- 6. Control Loop (100Hz) ---
        self.dt = 0.01  
        self.timer = self.create_timer(self.dt, self.control_loop)

    def joint_cb(self, msg):
        self.q_current = np.array(msg.position)

    def vla_cb(self, msg):
        self.last_vla_time = self.get_clock().now()
        self.v_attract = np.array([
            msg.linear.x, msg.linear.y, msg.linear.z,
            msg.angular.x, msg.angular.y, msg.angular.z
        ])

    def obstacle_cb(self, msg):
        self.obstacle_raw = msg

    def calculate_repulsive_velocity(self, elbow_pos, target_obstacle):
        if target_obstacle is None: return np.zeros(3)

        direction = elbow_pos - target_obstacle
        distance = np.linalg.norm(direction)
        safe_distance = 0.5  # 50cm safety bubble
        repel_gain = 1.0 

        if distance > safe_distance or distance == 0:
            return np.zeros(3)

        force_magnitude = repel_gain * (1.0/distance - 1.0/safe_distance) * (1.0 / distance**2)
        return (direction / distance) * force_magnitude

    def control_loop(self):
        if len(self.q_current) < 6: return 
            
        # Watchdog: Stop if task_sim (vla_cb) stops
        if (self.get_clock().now() - self.last_vla_time).nanoseconds / 1e9 > 0.2:
            self.v_attract = np.zeros(6)

        # 1. Transform Tilted Camera point to World Base
        if self.obstacle_raw is not None:
            try:
                trans = self.tf_buffer.lookup_transform('base_link', 'camera_link', rclpy.time.Time())
                p_base = do_transform_point(self.obstacle_raw, trans)
                self.obstacle_world = np.array([p_base.x, p_base.y, p_base.z])
            except Exception:
                pass

        # 2. Update Kinematics
        pin.forwardKinematics(self.model, self.data, self.q_current)
        pin.updateFramePlacements(self.model, self.data)

        # 3. Task Space Math (Hand Motion - The "DO")
        J_ee = pin.computeFrameJacobian(self.model, self.data, self.q_current, self.ee_frame_id, pin.ReferenceFrame.WORLD)
        lambda_sq = 0.01 
        JJT_ee = J_ee @ J_ee.T
        J_ee_damped_pinv = J_ee.T @ np.linalg.inv(JJT_ee + (lambda_sq**2) * np.eye(6))
        
        q_dot_task = J_ee_damped_pinv @ self.v_attract

        # 4. Avoidance Space Math (Elbow Dodge - The "AVOID")
        elbow_pos = self.data.oMf[self.elbow_frame_id].translation
        v_repulse = self.calculate_repulsive_velocity(elbow_pos, self.obstacle_world)
        
        J_elbow = pin.computeFrameJacobian(self.model, self.data, self.q_current, self.elbow_frame_id, pin.ReferenceFrame.WORLD)
        J_elbow_pos = J_elbow[:3, :] 
        JJT_elbow = J_elbow_pos @ J_elbow_pos.T
        J_elbow_damped_pinv = J_elbow_pos.T @ np.linalg.inv(JJT_elbow + (lambda_sq**2) * np.eye(3))
        
        q_dot_repulse = J_elbow_damped_pinv @ v_repulse

        # 5. Null-Space Projection: Combining "Avoid" + "Do"
        # This allows the robot to use its joints to dodge without moving its hand off-path
        I = np.eye(self.model.nv)
        null_space_projector = I - (J_ee_damped_pinv @ J_ee)
        
        q_dot_final = q_dot_task + (null_space_projector @ q_dot_repulse)
        q_dot_final = np.clip(q_dot_final, -0.6, 0.6)

        # 6. Integration & Publishing
        q_next = self.q_current + (q_dot_final * self.dt)

        msg = JointTrajectory()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = self.joint_names
        
        point1 = JointTrajectoryPoint()
        point1.positions = q_next.tolist()
        point1.velocities = q_dot_final.tolist()
        point1.time_from_start = Duration(sec=0, nanosec=int(self.dt * 1e9)) 
        
        point2 = JointTrajectoryPoint()
        point2.positions = (q_next + q_dot_final * self.dt).tolist()
        point2.velocities = [0.0] * 6
        point2.time_from_start = Duration(sec=0, nanosec=int(self.dt * 2 * 1e9))
        
        msg.points = [point1, point2]
        self.cmd_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = APFReactiveController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
