#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped

class TaskManager(Node):
    def __init__(self):
        super().__init__('task_manager')
        # This publishes to MoveIt Servo
        self.pub = self.create_publisher(TwistStamped, '/servo_node/delta_twist_cmds', 10)
        self.timer = self.create_timer(0.01, self.loop_callback)
        self.state = "MOVING_TO_PICK"
        self.counter = 0
        self.get_logger().info("Task Manager Loop Started - Sending commands to MoveIt Servo")

    def loop_callback(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"

        # Simple logic: Move +X for 3 seconds, then -X for 3 seconds
        if self.counter < 300:
            msg.twist.linear.x = 0.1  # Attractive force toward Pick
        else:
            msg.twist.linear.x = -0.1 # Attractive force toward Place
        
        self.pub.publish(msg)
        self.counter = (self.counter + 1) % 600

def main(args=None):
    rclpy.init(args=args)
    node = TaskManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

# CRITICAL: This is why it wasn't running before!
if __name__ == '__main__':
    main()
