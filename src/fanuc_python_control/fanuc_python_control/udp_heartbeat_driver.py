import rclpy
from rclpy.node import Node
import socket
import struct
import math
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose

class UDPHeartbeatDriver(Node):
    def __init__(self):
        super().__init__('udp_heartbeat_driver')
        
        # --- Connection Setup ---
        self.ip_robot = '192.168.1.100'  # Change to FANUC IP
        self.port = 60015                # Extracted from your xacro
        
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('0.0.0.0', self.port))
        self.sock.settimeout(0.010)      # 10ms timeout for the 8ms cycle
        
        # --- Formats ---
        self.status_fmt = "<IIIBBHHHIfffffffff" + "f"*18 
        self.command_fmt = "<IIIBBHBBHHHHfffffffff"
        
        # --- ROS 2 Comm ---
        self.pub_joints = self.create_publisher(JointState, '/robot_state/joints', 10)
        self.pub_pose = self.create_publisher(Pose, '/robot_state/pose', 10)
        self.sub_command = self.create_subscription(Pose, '/safe_command_pose', self.command_cb, 10)
        
        # Watchdog State
        self.latest_safe_pose = None
        self.current_w = 0.0
        self.current_p = 0.0
        self.current_r = 0.0
        
        self.get_logger().info("UDP Heartbeat Driver Online. Waiting for robot...")
        self.timer = self.create_timer(0.001, self.udp_loop)

    def command_cb(self, msg):
        # Update the target pose asynchronously whenever Node B finishes its math
        self.latest_safe_pose = msg

    def udp_loop(self):
        try:
            # 1. BLOCK UNTIL FANUC SENDS PACKET
            data, addr = self.sock.recvfrom(1024)
            if len(data) != 132:
                return
                
            unpacked = struct.unpack(self.status_fmt, data)
            seq_no = unpacked[2]
            
            # Extract Cartesian & Orientation
            current_x, current_y, current_z = unpacked[9], unpacked[10], unpacked[11]
            self.current_w, self.current_p, self.current_r = unpacked[12], unpacked[13], unpacked[14]
            
            # Extract Joint Angles (J1 to J6 are indices 18 to 23)
            # FANUC sends in Degrees, RTB needs Radians
            j1, j2, j3, j4, j5, j6 = unpacked[18:24]
            q_rad = [math.radians(j) for j in [j1, j2, j3, j4, j5, j6]]
            
            # 2. PUBLISH STATE FOR NODE B
            js_msg = JointState()
            js_msg.position = q_rad
            self.pub_joints.publish(js_msg)
            
            pose_msg = Pose()
            pose_msg.position.x = current_x
            pose_msg.position.y = current_y
            pose_msg.position.z = current_z
            # (Simplified orientation passing)
            self.pub_pose.publish(pose_msg)
            
            # 3. PREPARE THE REPLY COMMAND
            # If Node B died or is lagging, we echo the current position to freeze the robot safely
            target_x = current_x
            target_y = current_y
            target_z = current_z
            
            if self.latest_safe_pose is not None:
                target_x = self.latest_safe_pose.position.x
                target_y = self.latest_safe_pose.position.y
                target_z = self.latest_safe_pose.position.z

            # Pack and send immediately
            cmd_data = struct.pack(
                self.command_fmt,
                1, 1, seq_no,                  
                0, 0, 0, 0,                    
                0, 0, 0, 0, 0, 0,              
                target_x, target_y, target_z,  
                self.current_w, self.current_p, self.current_r, 
                0.0, 0.0, 0.0                  
            )
            
            self.sock.sendto(cmd_data, addr)
            
        except socket.timeout:
            pass 

def main(args=None):
    rclpy.init(args=args)
    node = UDPHeartbeatDriver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
