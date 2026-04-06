import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import math

class VerticalTaskGenerator(Node):
    def __init__(self):
        super().__init__('task_generator')
        self.publisher_ = self.create_publisher(Twist, '/vla/target_twist', 10)
        
        # Run at 100Hz to match the APF controller frequency
        self.timer = self.create_timer(0.01, self.timer_callback) 
        self.start_time = self.get_clock().now().nanoseconds / 1e9
        
        # Configuration
        self.velocity_magnitude = 0.1 # m/s
        self.toggle_duration = 3.0    # seconds per direction
        self.get_logger().info(f"Vertical Task started. Toggling every {self.toggle_duration}s.")

    def timer_callback(self):
        msg = Twist()
        curr_time = (self.get_clock().now().nanoseconds / 1e9) - self.start_time
        
        # Determine direction based on time elapsed
        # Using floor division by toggle_duration to alternate 0 and 1
        if (int(curr_time / self.toggle_duration) % 2) == 0:
            msg.linear.z = -self.velocity_magnitude  # Move Down
        else:
            msg.linear.z = self.velocity_magnitude   # Move Up

        # Strictly lock all other axes to 0.0 to prevent drift
        msg.linear.x = 0.0
        msg.linear.y = 0.0
        msg.angular.x = 0.0
        msg.angular.y = 0.0
        msg.angular.z = 0.0
        
        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = VerticalTaskGenerator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
