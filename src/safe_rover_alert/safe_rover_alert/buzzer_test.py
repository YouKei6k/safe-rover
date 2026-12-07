"""Interactively test the robot controller buzzer from a terminal."""

import time

import rclpy
from rclpy.node import Node
from ros_robot_controller_msgs.msg import BuzzerState


class BuzzerTest(Node):
    """Publish manual buzzer test patterns."""

    def __init__(self):
        super().__init__('safe_rover_buzzer_test')
        self.declare_parameter(
            'buzzer_topic', '/ros_robot_controller/set_buzzer')
        self.publisher = self.create_publisher(
            BuzzerState, self.get_parameter('buzzer_topic').value, 10)

    def wait_for_controller(self, timeout_seconds=3.0):
        """Wait briefly for the hardware controller topic subscriber."""
        deadline = time.monotonic() + timeout_seconds
        while rclpy.ok() and time.monotonic() < deadline:
            if self.publisher.get_subscription_count() > 0:
                return True
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.publisher.get_subscription_count() > 0

    def play(self, on_seconds, off_seconds, repeats):
        """Publish one configured beep pattern to the robot controller."""
        if not self.wait_for_controller():
            self.get_logger().error(
                '부저 제어 노드가 없습니다. ROS 2 부저 노드를 먼저 실행하세요.')
            return False

        message = BuzzerState()
        message.freq = 2500
        message.on_time = on_seconds
        message.off_time = off_seconds
        message.repeat = repeats
        self.publisher.publish(message)
        self.get_logger().info(
            '부저 명령 전송: %d회, 울림 %.2f초, 간격 %.2f초' %
            (repeats, on_seconds, off_seconds))
        return True


def main(args=None):
    """Read 1 or 2 from the terminal and play the matching pattern."""
    rclpy.init(args=args)
    node = BuzzerTest()
    print('부저 시험: 1=짧게 2회, 2=길게 3회, 0=종료')
    try:
        while rclpy.ok():
            try:
                choice = input('입력 (1/2/0): ').strip()
            except EOFError:
                break

            if choice == '0':
                break
            if choice == '1':
                node.play(on_seconds=0.15, off_seconds=0.15, repeats=2)
            elif choice == '2':
                node.play(on_seconds=0.60, off_seconds=0.15, repeats=3)
            else:
                print('1, 2, 0 중 하나를 입력하세요.')
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
