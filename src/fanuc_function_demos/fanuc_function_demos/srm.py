import threading
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory
from builtin_interfaces.msg import Duration


class FanucSRMNode(Node):
    def __init__(self):
        super().__init__('fanuc_srm_node')

        self.current_joint_names = []
        self.current_joint_positions = {}

        self.callback_group = ReentrantCallbackGroup()

        self.joint_state_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10,
            callback_group=self.callback_group,
        )

        self.trajectory_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/joint_trajectory_controller/follow_joint_trajectory',
            callback_group=self.callback_group,
        )

    def joint_state_callback(self, msg: JointState):
        self.current_joint_names = list(msg.name)
        self.current_joint_positions = dict(zip(msg.name, msg.position))

    def has_joint_state(self) -> bool:
        return bool(self.current_joint_names)

    def get_current_joint_string(self) -> str:
        if not self.has_joint_state():
            return 'No joint state received yet.'
        lines = []
        for name in self.current_joint_names:
            position = self.current_joint_positions.get(name, 0.0)
            lines.append(f'{name}: {position:.6f}')
        return '\n'.join(lines)

    def wait_for_trajectory_server(self, timeout_sec: float = 5.0) -> bool:
        self.get_logger().info('Waiting for trajectory action server...')
        return self.trajectory_client.wait_for_server(timeout_sec=timeout_sec)

    def send_joint_positions(self, target_positions: dict, duration_sec: float = 1.0) -> bool:
        if not self.has_joint_state():
            self.get_logger().warning('No joint state available; cannot send trajectory goal.')
            return False

        if not self.wait_for_trajectory_server():
            self.get_logger().error('Trajectory action server not available.')
            return False

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = self.current_joint_names

        point = JointTrajectoryPoint()
        point.positions = [
            float(target_positions.get(name, self.current_joint_positions.get(name, 0.0)))
            for name in self.current_joint_names
        ]
        point.time_from_start = Duration(
            sec=int(duration_sec),
            nanosec=int((duration_sec - int(duration_sec)) * 1e9),
        )

        goal.trajectory.points = [point]
        goal.trajectory.header.stamp = self.get_clock().now().to_msg()

        send_goal_future = self.trajectory_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_goal_future)

        goal_handle = send_goal_future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Trajectory goal rejected.')
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result().result

        if result.error_code == 0:
            self.get_logger().info('Trajectory goal succeeded.')
            return True

        self.get_logger().error(f'Trajectory goal failed with error_code={result.error_code}')
        return False


def main():
    rclpy.init()
    node = FanucSRMNode()

    ros_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    try:
        print('Starting srm.py: read current joint positions and send joint commands.')
        while rclpy.ok():
            if node.has_joint_state():
                print('\nCurrent joint positions:')
                print(node.get_current_joint_string())
                print('\nEnter target joint values as comma-separated numbers.')
                print('Example: 0.0, 0.0, 1.57, 0.0, 0.0, 0.0')
                print('Type "q" to quit.')

                line = input('Target joints> ').strip()
                if line.lower() == 'q':
                    break

                try:
                    values = [float(x.strip()) for x in line.split(',') if x.strip() != '']
                except ValueError:
                    print('Invalid input. Use numeric values separated by commas.')
                    continue

                if len(values) != len(node.current_joint_names):
                    print(f'Expected {len(node.current_joint_names)} values, got {len(values)}.')
                    continue

                targets = dict(zip(node.current_joint_names, values))
                success = node.send_joint_positions(targets, duration_sec=1.0)
                print('Command sent.' if success else 'Command failed.')
            else:
                print('Waiting for /joint_states...')
                rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()
        ros_thread.join(timeout=1.0)


if __name__ == '__main__':
    main()
