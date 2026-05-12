#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import socket
import struct
import time
from sensor_msgs.msg import JointState

# FANUC Stream Motion Protocol Constants
ROBOT_IP = "192.168.1.2"  # Replace with your robot's IP
UDP_PORT = 60015            # Fixed port for Stream Motion

# Struct Formats (Big-Endian)
INIT_FMT = '>II'
STAT_FMT = '>III BBHHH I 9f 9f 9f'
CMD_FMT = '>III BBHH BBHHHH 9f'

class FanucStreamMotion(Node):
    def __init__(self):
        super().__init__('fanuc_stream_motion_node')
        
        # Publishers and Subscribers
        self.joint_pub = self.create_publisher(JointState, '/fanuc/joint_states', 10)
        self.create_subscription(JointState, '/fanuc/joint_cmd', self.cmd_callback, 10)
        
        # Socket Setup
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(1.0)
        
        # State Variables
        self.current_joints = [0.0] * 9
        self.target_joints = None  # Will latch to current position on first packet
        
    def cmd_callback(self, msg):
        """Callback to update the desired target joint positions from ROS"""
        if len(msg.position) >= 6:
            # Update target (pad to 9 axes for the packet format)
            new_target = list(msg.position)
            while len(new_target) < 9:
                new_target.append(0.0)
            self.target_joints = new_target[:9]

    def run(self):
        self.get_logger().info(f"Connecting to FANUC Stream Motion at {ROBOT_IP}:{UDP_PORT}...")
        
        # 1. Send Status Output Start Packet
        init_pkt = struct.pack(INIT_FMT, 0, 1) # Packet Type 0, Version 1
        self.sock.sendto(init_pkt, (ROBOT_IP, UDP_PORT))
        
        try:
            # rclpy.ok() replaces rospy.is_shutdown()
            while rclpy.ok():
                # Spin once to process incoming ROS 2 messages (like the joint_cmd subscriber)
                rclpy.spin_once(self, timeout_sec=0.0)
                
                try:
                    # 2. Receive Status Packet
                    # The robot sends this every 8ms. This blocking call naturally paces the loop.
                    data, addr = self.sock.recvfrom(2048)
                    if len(data) != struct.calcsize(STAT_FMT):
                        continue
                        
                    unpacked = struct.unpack(STAT_FMT, data)
                    seq_no = unpacked[2]
                    status_byte = unpacked[3]
                    
                    # Extract Joint Positions (Indices 18 to 26 in the unpacked tuple)
                    self.current_joints = unpacked[18:27]
                    
                    # Initialize target on first loop to hold current position safely
                    if self.target_joints is None:
                        self.target_joints = list(self.current_joints)
                    
                    # Publish to ROS 2
                    js_msg = JointState()
                    js_msg.header.stamp = self.get_clock().now().to_msg() # ROS 2 Time
                    js_msg.name = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']
                    js_msg.position = self.current_joints[:6]
                    self.joint_pub.publish(js_msg)
                    
                    # 3. Check if Robot is Waiting for Command Packets
                    if status_byte & 0x01:
                        cmd_args = [
                            1, 1, seq_no, 0, 
                            0, 0, 0, 1, 
                            0, 0, 0, 0, 0
                        ]
                        cmd_args.extend(self.target_joints)
                        
                        cmd_pkt = struct.pack(CMD_FMT, *cmd_args)
                        self.sock.sendto(cmd_pkt, (ROBOT_IP, UDP_PORT))
                        
                except socket.timeout:
                    self.get_logger().warn("Timeout waiting for robot status packet. Retrying connection...")
                    self.sock.sendto(init_pkt, (ROBOT_IP, UDP_PORT))
                
                # Tiny sleep to yield CPU just in case of tight looping
                time.sleep(0.001)
                
        finally:
            # Graceful Shutdown: Send Status Output Stop Packet
            self.get_logger().info("Shutting down... Sending stop packet.")
            stop_pkt = struct.pack(INIT_FMT, 2, 1)
            self.sock.sendto(stop_pkt, (ROBOT_IP, UDP_PORT))
            self.sock.close()

def main(args=None):
    rclpy.init(args=args)
    node = FanucStreamMotion()
    
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        # Clean up the node on shutdown
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
