import rclpy
from rclpy.node import Node
import tf2_ros
import numpy as np
import roboticstoolbox as rtb
import spatialmath as sm  
import subprocess
import tempfile
import socket
import threading
import struct
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

class SimWholeBodyController(Node):
    def __init__(self):
        super().__init__('sim_whole_body_controller')
        
        # --- 0. ROS Parameters for Architecture ---
        self.declare_parameter('mode', 'STREAM_MOTION') 
        self.declare_parameter('input_source', 'ROS_TOPIC') 
        
        self.mode = self.get_parameter('mode').value
        self.input_source = self.get_parameter('input_source').value
        self.get_logger().info(f"Controller Online -> Mode: {self.mode} | Input: {self.input_source}")
        
        # --- 1. Load the Robot Model via Xacro ---
        xacro_path = "/home/wh0p3/ws_fanuc/src/fanuc_driver/fanuc_hardware_interface/robot/crx10ia_l.urdf.xacro"
        
        try:
            self.get_logger().info("Compiling Xacro to URDF...")
            urdf_string = subprocess.check_output([
                'xacro', 
                xacro_path, 
                'robot_ip:=192.168.1.100', 
                'use_mock:=true'
            ]).decode('utf-8')
            
            with tempfile.NamedTemporaryFile(mode='w', suffix='.urdf', delete=False) as temp_urdf:
                temp_urdf.write(urdf_string)
                temp_urdf_path = temp_urdf.name

            self.robot = rtb.ERobot.URDF(temp_urdf_path)
            self.get_logger().info("CRX-10iA model loaded successfully.")
        except subprocess.CalledProcessError as e:
            self.get_logger().error(f"Failed to compile Xacro: {e}")
            raise

        self.primary_links = ['J3_link', 'J4_link', 'J5_link', 'J6_link', 'end_effector'] 
        self.joint_names = ['J1', 'J2', 'J3', 'J4', 'J5', 'J6']
        
        # --- 2. Tuning Parameters ---
        self.dt = 0.008                  
        self.rho_0 = 800.0               
        self.v_max_joint = 0.5           
        self.r_obj = 100.0               
        self.k_att = 2.0                 
        self.k_rep = 50000000.0           
        
        # State variables
        self.q_curr = np.zeros(6)
        self.q_cmd = None  
        self.delta_q = np.zeros(6) 
        self.joints_received = False
        self.p_curr = np.zeros(3)
        self.target_pos = None  
        self.target_R = None  
        
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.human_frames = ['human_wrist_r', 'human_wrist_l', 'human_elbow_r', 'human_elbow_l', 'human_head']
        
        # --- 3. Architecture Routing (ROS vs UDP) ---
        self.sub_target = self.create_subscription(Pose, '/target_pose', self.target_cb, 10)
        
        if self.input_source == 'ROS_TOPIC':
            self.sub_joints = self.create_subscription(JointState, '/joint_states', self.joints_cb, 10)
            self.pub_command = self.create_publisher(JointTrajectory, '/joint_trajectory_controller/joint_trajectory', 10)
            self.pub_dpm = self.create_publisher(JointState, '/dpm_joint_offsets', 10)
            self.timer = self.create_timer(self.dt, self.control_loop)
            
        elif self.input_source == 'UDP':
            self.udp_ip = "0.0.0.0" 
            self.udp_port = 1224 
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.bind((self.udp_ip, self.udp_port))
            
            self.udp_thread = threading.Thread(target=self.udp_listen_loop, daemon=True)
            self.udp_thread.start()

    def joints_cb(self, msg):
        try:
            self.q_curr = np.array([msg.position[msg.name.index(j)] for j in self.joint_names])
            self.joints_received = True 
        except ValueError:
            pass

    def target_cb(self, msg):
        self.target_pos = np.array([msg.position.x, msg.position.y, msg.position.z])
        w, x, y, z = msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z
        self.target_R = sm.UnitQuaternion(w, [x, y, z]).R

    def udp_listen_loop(self):
        self.get_logger().info(f"Listening for UDP packets on port {self.udp_port}...")
        while rclpy.ok():
            try:
                data, addr = self.sock.recvfrom(1024)
                # Parse packet...
                self.joints_received = True
                self.control_loop()
                # Send packet...
            except Exception as e:
                self.get_logger().error(f"UDP Loop Error: {e}")

    # --- THE MATHEMATICAL BRAIN ---
    def control_loop(self):
        if not self.joints_received or self.target_pos is None or self.target_R is None:
            return

        if self.q_cmd is None:
            self.q_cmd = self.q_curr.copy()

        # --- Part 1: Attractive Force ---
        q_dot_att = np.zeros(self.robot.n)
        T_tcp = self.robot.fkine(self.q_curr, end='end_effector')
        p_curr = T_tcp.t * 1000.0  
        R_curr = T_tcp.R           
        
        e_p = (self.target_pos - p_curr) / 1000.0
        e_r = 0.5 * (np.cross(R_curr[:,0], self.target_R[:,0]) + 
                     np.cross(R_curr[:,1], self.target_R[:,1]) + 
                     np.cross(R_curr[:,2], self.target_R[:,2]))
        
        v_att_cartesian = np.concatenate([self.k_att * e_p, self.k_att * e_r])
        
        J_tcp_raw = self.robot.jacob0(self.q_curr, end='end_effector')
        J_tcp = np.zeros((6, self.robot.n))
        J_tcp[:, :J_tcp_raw.shape[1]] = J_tcp_raw
        
        J_tcp_pinv = np.linalg.pinv(J_tcp)
        q_dot_att = J_tcp_pinv @ v_att_cartesian

        # --- Part 2: Repulsive Force ---
        q_dot_avoid_total = np.zeros(self.robot.n) 
        
        active_points = []
        for name in self.primary_links:
            P = self.robot.fkine(self.q_curr, end=name).t * 1000.0
            J_raw = self.robot.jacob0(self.q_curr, end=name)[:3, :]
            J_padded = np.zeros((3, self.robot.n))
            J_padded[:, :J_raw.shape[1]] = J_raw
            active_points.append({'pos': P, 'jac': J_padded})
            
        virtual_points = []
        for i in range(len(active_points) - 1):
            P_mid = (active_points[i]['pos'] + active_points[i+1]['pos']) / 2.0
            J_mid = (active_points[i]['jac'] + active_points[i+1]['jac']) / 2.0
            virtual_points.append({'pos': P_mid, 'jac': J_mid})
            
        all_control_points = active_points + virtual_points

        for point in all_control_points:
            closest_human_pt = None
            min_dist = float('inf')
            
            for frame in self.human_frames:
                try:
                    t = self.tf_buffer.lookup_transform('base_link', frame, rclpy.time.Time())
                    h_pt = np.array([t.transform.translation.x * 1000.0,
                                     t.transform.translation.y * 1000.0,
                                     t.transform.translation.z * 1000.0])
                    dist = np.linalg.norm(point['pos'] - h_pt)
                    if dist < min_dist:
                        min_dist = dist
                        closest_human_pt = h_pt
                except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
                    continue
            
            if closest_human_pt is not None:
                # FIX 1: Anti-Ghosting Limit 
                # If human is inside the 100mm bubble, clamp to 1mm so it repels aggressively
                d_eff = max(min_dist - self.r_obj, 1.0) 
                
                if d_eff < self.rho_0:
                    rep_mag = self.k_rep * (1.0/d_eff - 1.0/self.rho_0) * (1.0/(d_eff**2))
                    dir_vec = (point['pos'] - closest_human_pt) / min_dist
                    v_rep_link = rep_mag * dir_vec
                    
                    J_pinv = np.linalg.pinv(point['jac'])
                    q_dot_avoid = J_pinv @ v_rep_link
                    q_dot_avoid_total += q_dot_avoid

        # --- Part 3: Resultant & Safety Limits ---
        q_dot_res = q_dot_att + q_dot_avoid_total
        
        # FIX 2: Trap Detector (Local Minima Escape)
        dist_to_target = np.linalg.norm(e_p * 1000.0) # in mm
        if dist_to_target > 20.0 and np.linalg.norm(q_dot_res) < 0.05:
            # We are far from target but stalled out. Inject a swirl to side-step.
            q_dot_res += np.array([0.1, -0.1, 0.1, -0.1, 0.1, -0.1]) 

        q_dot_res[np.abs(q_dot_res) < 0.001] = 0.0
        
        # 1. Limit Velocity
        q_dot_res = np.clip(q_dot_res, -self.v_max_joint, self.v_max_joint)

        self.delta_q = q_dot_res * self.dt
        self.q_cmd = self.q_cmd + self.delta_q

        # FIX 3: Enforce Absolute Joint Position Limits from URDF
        # self.robot.qlim[0] = lower limits, self.robot.qlim[1] = upper limits
        if hasattr(self.robot, 'qlim') and self.robot.qlim is not None:
            self.q_cmd = np.clip(self.q_cmd, self.robot.qlim[0, :], self.robot.qlim[1, :])

        # --- Part 4: Publish ---
        if self.input_source == 'ROS_TOPIC':
            if self.mode == 'STREAM_MOTION':
                msg = JointTrajectory()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.joint_names = self.joint_names
                
                point = JointTrajectoryPoint()
                point.positions = self.q_cmd.tolist()
                
                time_from_start = Duration()
                time_from_start.sec = 0
                time_from_start.nanosec = int(self.dt * 1e9 * 1.5) 
                point.time_from_start = time_from_start
                
                msg.points.append(point)
                self.pub_command.publish(msg)
                
            elif self.mode == 'DPM':
                msg = JointState()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.name = self.joint_names
                msg.position = self.delta_q.tolist()
                self.pub_dpm.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = SimWholeBodyController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()