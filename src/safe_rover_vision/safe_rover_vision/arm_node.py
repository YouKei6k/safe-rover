"""팔 자세 서비스 노드 (arm_pose).

/safe_rover/set_arm_pose (SetArmPose): pose = "PATROL" 또는 "HOME"
- 팔 명령 토픽(/ros_robot_controller/bus_servo/set_position)으로 서보 1~5번 값을 보냄
- 동작 시간(duration)만큼 기다린 뒤 응답 → 순찰 노드는 응답을 받으면 팔이 다 움직인 것으로 보면 됨
- 탐지 노드는 같은 토픽을 보고 PATROL 자세일 때만 위험을 판단함
"""
import time

import rclpy
from rclpy.node import Node

from safe_rover_interfaces.srv import SetArmPose

from .arm_poses import POSES, servo_targets

try:
    from ros_robot_controller_msgs.msg import ServoPosition, ServosPosition
except ImportError:          # 로봇 도커가 아닌 곳
    ServoPosition = ServosPosition = None


class ArmPose(Node):
    def __init__(self):
        super().__init__('safe_rover_arm_pose')
        self.declare_parameter('servo_topic', '/ros_robot_controller/bus_servo/set_position')
        self.declare_parameter('duration', 2.0)          # 팔이 움직이는 시간(초)
        self.declare_parameter('wait', True)             # 움직임이 끝날 때까지 기다렸다가 응답
        self.declare_parameter('patrol_pose', POSES['PATROL'])
        self.declare_parameter('home_pose', POSES['HOME'])
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.duration = float(g('duration'))
        self.wait = bool(g('wait'))
        self.poses = {'PATROL': list(g('patrol_pose')), 'HOME': list(g('home_pose'))}
        self.current = 'UNKNOWN'
        if ServosPosition is None:
            raise RuntimeError('ros_robot_controller_msgs가 없음 (로봇 도커에서 실행)')
        self.pub = self.create_publisher(ServosPosition, g('servo_topic'), 10)
        self.create_service(SetArmPose, '/safe_rover/set_arm_pose', self.on_set)
        self.get_logger().info('팔 자세 서비스 대기: /safe_rover/set_arm_pose (PATROL / HOME, {:.1f}초)'.format(self.duration))

    def on_set(self, req, res):
        try:
            name, targets = servo_targets(req.pose, self.poses)
        except ValueError as e:
            res.success, res.message = False, str(e)
            self.get_logger().warn(res.message)
            return res
        msg = ServosPosition()
        msg.duration = self.duration
        for sid, pulse in targets:
            sp = ServoPosition()
            sp.id, sp.position = sid, pulse
            msg.position.append(sp)
        self.pub.publish(msg)
        self.get_logger().info('팔 {} → {}'.format(self.current, name))
        if self.wait:
            time.sleep(self.duration)
        self.current = name
        res.success, res.message = True, '{} 자세 완료'.format(name) if self.wait else '{} 자세 명령 보냄'.format(name)
        return res


def main():
    rclpy.init()
    node = ArmPose()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
