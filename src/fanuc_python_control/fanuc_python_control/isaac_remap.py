import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

class JointRemapperNode(Node):
    def __init__(self):
        super().__init__('joint_remapper_node')
        
        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.listener_callback,
            10)
        
        self.publisher_ = self.create_publisher(
            JointState,
            '/joint_states_new',
            10)
            
        # 1. THE NAMING DICTIONARY (Fanuc -> Isaac Sim)
        self.joint_map = {
            'J1': 'J1',
            'J2': 'J2',
            'J4': 'J4',
            'J5': 'J5',
            'J6': 'J6',
            'J3': 'J3'
        }
        
        # 2. THE STRICT ORDER LIST
        # Forces the output to perfectly match Isaac Sim's J1->J6 sequential expectation
        self.target_order = [
            'J1',
            'J2',
            'J3',
            'J4',
            'J5',
            'J6'
        ]
        
        # Create a reverse map to find the Fanuc source for each Isaac target
        self.reverse_map = {v: k for k, v in self.joint_map.items()}
        
        self.get_logger().info(f"Remapper running. Enforcing exact Isaac Sim order: {self.target_order}")

    def listener_callback(self, msg):
        new_msg = JointState()
        new_msg.header = msg.header
        
        # Clean incoming names to handle the literal '"J1"' quotes shown in your terminal
        clean_names = [name.replace('"', '').replace("'", "") for name in msg.name]
        
        # Zip incoming data into dictionaries
        incoming_positions = dict(zip(clean_names, msg.position))
        incoming_velocities = dict(zip(clean_names, msg.velocity)) if msg.velocity else {}
        incoming_efforts = dict(zip(clean_names, msg.effort)) if msg.effort else {}

        # Build the new message strictly following your target_order
        for target_name in self.target_order:
            # Look up what this joint is called on the Fanuc side
            if target_name in self.reverse_map:
                original_name = self.reverse_map[target_name]
                
                # Append the matched data in the perfect order
                if original_name in incoming_positions:
                    new_msg.name.append(target_name)
                    new_msg.position.append(incoming_positions[original_name])
                    
                    if original_name in incoming_velocities:
                        new_msg.velocity.append(incoming_velocities[original_name])
                        
                    if original_name in incoming_efforts:
                        new_msg.effort.append(incoming_efforts[original_name])

        # Publish the cleanly ordered message
        if new_msg.name:
            self.publisher_.publish(new_msg)

def main(args=None):
    rclpy.init(args=args)
    node = JointRemapperNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down joint remapper...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
