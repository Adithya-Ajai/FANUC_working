import rclpy
from rclpy.node import Node
import time
import math
from geometry_msgs.msg import Pose

def euler_to_quaternion(roll, pitch, yaw):
    """Converts Euler angles to quaternion components."""
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    
    return qx, qy, qz, qw

class DummyEnvironment(Node):
    def __init__(self):
        super().__init__('dummy_environment')
        
        self.pub_target = self.create_publisher(Pose, '/target_pose', 10)
        self.timer = self.create_timer(0.02, self.timer_cb)
        self.start_time = time.time()
        
        # Memory variable to track previous yaw and prevent flips
        self.prev_yaw = 0.0 
        
        self.get_logger().info("6DOF Target Generator Online. Broadcasting full-scale YZ-plane path...")

    def unwrap_angle(self, current_angle, previous_angle):
        """Prevents instant 360-degree flips by smoothing out the math boundary."""
        diff = current_angle - previous_angle
        
        if diff > math.pi:
            current_angle -= 2 * math.pi
        elif diff < -math.pi:
            current_angle += 2 * math.pi
            
        return current_angle

    def timer_cb(self):
        t = time.time() - self.start_time

        # 12 seconds per full lap (3 seconds per edge)
        cycle_time = 12.0
        phase = (t % cycle_time) / (cycle_time / 4.0)  
        
        # 1. TRANSLATION: Y and Z (The Square Path on the vertical wall)
        if phase < 1.0:
            target_z = 400.0
            target_y = 300.0 - (600.0 * phase)
        elif phase < 2.0:
            p = phase - 1.0
            target_z = 400.0 + (300.0 * p)
            target_y = -300.0
        elif phase < 3.0:
            p = phase - 2.0
            target_z = 700.0
            target_y = -300.0 + (600.0 * p)
        else:
            p = phase - 3.0
            target_z = 700.0 - (300.0 * p)
            target_y = 300.0

        # TRANSLATION: X (Depth)
        # Robot reaches ~500mm forward, gently bobbing in and out
        target_x = 500.0 + 50.0 * math.sin(t) 

        # 2. DEFINING THE TARGET: Center of the vertical square
        center_x = 800.0  # Placed further out so the tool points forward/through the shape
        center_y = 0.0    # Midpoint of Y bounds (300 and -300)
        center_z = 550.0  # Midpoint of Z bounds (400 and 700)

        # 3. ROTATION: "Look-At" Math to face the center
        dx = center_x - target_x
        dy = center_y - target_y
        dz = center_z - target_z
        distance_xy = math.hypot(dx, dy)

        # Calculate Euler Angles with smoothing
        raw_yaw = math.atan2(dy, dx)            
        yaw = self.unwrap_angle(raw_yaw, self.prev_yaw)
        self.prev_yaw = yaw 
        
        # Negative dz because standard 3D pitch rules dictate negative = nose UP
        pitch = math.atan2(-dz, distance_xy) 
        roll = 0.3 * math.sin(t * 1.5)      # Gentle twist

        # Convert to Quaternion for ROS Pose
        qx, qy, qz, qw = euler_to_quaternion(roll, pitch, yaw)

        # 4. PUBLISH (Restored to full original units!)
        pose_msg = Pose()
        pose_msg.position.x = target_x 
        pose_msg.position.y = target_y 
        pose_msg.position.z = target_z 
        pose_msg.orientation.x = qx
        pose_msg.orientation.y = qy
        pose_msg.orientation.z = qz
        pose_msg.orientation.w = qw
        self.pub_target.publish(pose_msg)

def main(args=None):
    rclpy.init(args=args)
    node = DummyEnvironment()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()