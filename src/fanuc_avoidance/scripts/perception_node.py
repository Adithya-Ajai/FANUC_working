#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
import cv2
import mediapipe as mp

class PerceptionNode(Node):
    def __init__(self):
        super().__init__('perception_node')
        self.pub = self.create_publisher(Point, '/human_skeleton/wrist', 10)
        self.cap = cv2.VideoCapture(0) # Assuming RealSense is dev 0
        self.mp_pose = mp.solutions.pose.Pose()

    def run(self):
        while rclpy.ok():
            ret, frame = self.cap.read()
            if not ret: continue
            
            # Convert to RGB for MediaPipe
            results = self.mp_pose.process(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
            
            if results.pose_landmarks:
                # Get Right Wrist (Landmark 16)
                wrist = results.pose_landmarks.landmark[16]
                msg = Point()
                msg.x = wrist.x # You'll need to scale these by depth
                msg.y = wrist.y
                msg.z = wrist.z
                self.pub.publish(msg)
            
            cv2.waitKey(1)

def main():
    rclpy.init()
    node = PerceptionNode()
    node.run()
    rclpy.shutdown()
