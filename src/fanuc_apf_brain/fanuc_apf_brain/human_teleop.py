import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseArray, Pose
import sys
import select
import termios
import tty

# --- Key Bindings ---
moveBindings = {
    '\x1b[A': ( 1.0,  0.0,  0.0), # Up Arrow    : +X (Forward)
    '\x1b[B': (-1.0,  0.0,  0.0), # Down Arrow  : -X (Backward)
    '\x1b[D': ( 0.0,  1.0,  0.0), # Left Arrow  : +Y (Left)
    '\x1b[C': ( 0.0, -1.0,  0.0), # Right Arrow : -Y (Right)
    'w':      ( 0.0,  0.0,  1.0), # 'w'         : +Z (Up)
    's':      ( 0.0,  0.0, -1.0), # 's'         : -Z (Down)
}

def getKey(settings):
    """Reads a single keypress from the Unix terminal."""
    tty.setraw(sys.stdin.fileno())
    # Wait for 0.1 seconds for input
    rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
    if rlist:
        key = sys.stdin.read(1)
        # If it's an escape character, read the next two bytes for arrow keys
        if key == '\x1b':
            key += sys.stdin.read(2)
    else:
        key = ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key

def main(args=None):
    # Save terminal settings to restore them later
    settings = termios.tcgetattr(sys.stdin)
    
    rclpy.init(args=args)
    node = rclpy.create_node('human_teleop_node')
    pub = node.create_publisher(PoseArray, '/human_pose', 10)

    # Starting Position
    x = 1.75
    y = -1.1
    z = 1.5
    
    # How far to move per key press (5cm)
    step = 0.05 

    print("====================================")
    print("🧍 Virtual Human Teleop is ONLINE! ")
    print("====================================")
    print("Use Arrow Keys to move X/Y (Forward/Back/Left/Right)")
    print("Use 'W' and 'S' to move Z (Up/Down)")
    print("CTRL-C to quit")
    print("------------------------------------")

    try:
        while rclpy.ok():
            key = getKey(settings)
            
            # Catch Ctrl+C to exit cleanly
            if key == '\x03': 
                break
                
            # If a valid key was pressed, update coordinates
            if key in moveBindings.keys():
                x += moveBindings[key][0] * step
                y += moveBindings[key][1] * step
                z += moveBindings[key][2] * step
                print(f"\rCurrent Position --> X: {x:.2f} | Y: {y:.2f} | Z: {z:.2f}    ", end='')

            # Continually publish the pose so the APF node always has fresh TF timestamps
            msg = PoseArray()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            
            pose = Pose()
            pose.position.x = float(x)
            pose.position.y = float(y)
            pose.position.z = float(z)
            msg.poses.append(pose)
            
            pub.publish(msg)

    except Exception as e:
        print(f"Error: {e}")

    finally:
        # Restore terminal to normal before exiting
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
