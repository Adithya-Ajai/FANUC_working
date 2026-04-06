#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import TransformStamped
from cv_bridge import CvBridge
import cv2
import mediapipe as mp
import numpy as np
from tf2_ros import TransformBroadcaster
import math

class FullBodyPerception(Node):
    def __init__(self):
        super().__init__('full_body_perception')
        self.bridge = CvBridge()
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # 1. MediaPipe Full Pose
        self.mp_pose = mp.solutions.pose.Pose(
            model_complexity=1,
            min_detection_confidence=0.5,
            min_tracking_confidence=0.5
        )
        self.mp_drawing = mp.solutions.drawing_utils
        self.mp_drawing_styles = mp.solutions.drawing_styles

        # 2. Subscriptions to RealSense
        self.create_subscription(Image, '/camera/camera/color/image_raw', self.image_callback, 10)
        self.create_subscription(Image, '/camera/camera/aligned_depth_to_color/image_raw', self.depth_callback, 10)
        
        self.current_depth_frame = None
        
        # 3. Static TF Broadcaster (Camera to Base Link)
        self.create_timer(0.1, self.broadcast_camera_tf)

        # Map MediaPipe indices to the TF frame names the controller is looking for
        self.joint_map = {
            0: 'human_head',
            13: 'human_elbow_l',
            14: 'human_elbow_r',
            15: 'human_wrist_l',
            16: 'human_wrist_r'
        }
        
        self.get_logger().info("RealSense Perception Online. Awaiting video feed...")

    def euler_to_quaternion(self, roll, pitch, yaw):
        qx = np.sin(roll/2) * np.cos(pitch/2) * np.cos(yaw/2) - np.cos(roll/2) * np.sin(pitch/2) * np.sin(yaw/2)
        qy = np.cos(roll/2) * np.sin(pitch/2) * np.cos(yaw/2) + np.sin(roll/2) * np.cos(pitch/2) * np.sin(yaw/2)
        qz = np.cos(roll/2) * np.cos(pitch/2) * np.sin(yaw/2) - np.sin(roll/2) * np.sin(pitch/2) * np.cos(yaw/2)
        qw = np.cos(roll/2) * np.cos(pitch/2) * np.cos(yaw/2) + np.sin(roll/2) * np.sin(pitch/2) * np.sin(yaw/2)
        return [qx, qy, qz, qw]

    def broadcast_camera_tf(self):
        """ Anchors the RealSense camera to the Robot's Base """
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base_link'
        t.child_frame_id = 'camera_link'
        
        # IMPORTANT: Change these to match your physical setup!
        # Example: Camera is 1 meter in front of the robot, 1 meter high, looking directly at it
        t.transform.translation.x = 0.0 
        t.transform.translation.y = 0.0  
        t.transform.translation.z = 1.0  
        
        # Example: Rotate 180 degrees (3.14 rad) around Z so the camera points back at the robot
        q = self.euler_to_quaternion(0.0, 3.14159*(3/4), 0.0)
        t.transform.rotation.x = q[0]
        t.transform.rotation.y = q[1]
        t.transform.rotation.z = q[2]
        t.transform.rotation.w = q[3]
        
        self.tf_broadcaster.sendTransform(t)

    def depth_callback(self, msg):
        self.current_depth_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')

    def image_callback(self, msg):
        if self.current_depth_frame is None: return

        try:
            # Convert ROS Image to OpenCV format
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            h, w, _ = frame.shape
            rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            
            # Run AI Pose Detection
            results = self.mp_pose.process(rgb_frame)

            if results.pose_landmarks:
                # 1. Draw the AI skeleton onto the live video feed
                self.mp_drawing.draw_landmarks(
                    frame, 
                    results.pose_landmarks, 
                    mp.solutions.pose.POSE_CONNECTIONS,
                    landmark_drawing_spec=self.mp_drawing_styles.get_default_pose_landmarks_style()
                )

                # 2. Extract 3D coordinates and broadcast them to the TF Tree
                for idx, frame_name in self.joint_map.items():
                    lm = results.pose_landmarks.landmark[idx]
                    
                    # Convert normalized AI coordinates (0.0 to 1.0) to pixel coordinates
                    px, py = int(lm.x * w), int(lm.y * h)

                    if 0 <= px < w and 0 <= py < h:
                        # Grab the depth value at that exact pixel
                        depth_mm = self.current_depth_frame[py, px]
                        
                        if depth_mm > 0:
                            z_m = float(depth_mm) / 1000.0
                            x_m = (lm.x - 0.5) * z_m
                            y_m = (lm.y - 0.5) * z_m
                            
                            # Broadcast the dynamic joint frame relative to the camera
                            t = TransformStamped()
                            t.header.stamp = self.get_clock().now().to_msg()
                            t.header.frame_id = 'camera_link'
                            t.child_frame_id = frame_name
                            
                            t.transform.translation.x = x_m
                            t.transform.translation.y = y_m
                            t.transform.translation.z = z_m
                            t.transform.rotation.w = 1.0 
                            self.tf_broadcaster.sendTransform(t)

            # Show the live feed window
            cv2.imshow("RealSense Live TF Feed", frame)
            cv2.waitKey(1)
            
        except Exception as e:
            self.get_logger().error(f"Vision Error: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = FullBodyPerception()
    rclpy.spin(node)
    cv2.destroyAllWindows()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
