"""F-08 위험 시 정지 노드 (risk_stop).

/safe_rover/risk 를 받아 정지 기준 이상이면
1. 순찰 액션(/safe_rover/patrol)의 모든 목표를 취소 -> 순찰 노드가 PAUSED, 위치 기억 (12/7 규칙)
2. 바퀴에 정지 속도(0)를 잠깐 보냄 -> 취소가 늦어도 바로 멈춤 (NF-07: 1초 이내)
재개는 관리자 화면의 재개 버튼(같은 액션 목표를 다시 보냄)으로 한다.
"""
import time

import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from rclpy.node import Node

from safe_rover_interfaces.msg import PatrolStatus, Risk

from .stop_policy import StopPolicy


class RiskStop(Node):
    def __init__(self):
        super().__init__('safe_rover_risk_stop')
        self.declare_parameter('stop_level', 1)          # 1: 주의부터 정지(미착용 포함), 2: 위험만
        self.declare_parameter('patrol_action', '/safe_rover/patrol')
        self.declare_parameter('cmd_vel_topic', '/controller/cmd_vel')
        self.declare_parameter('zero_sec', 1.0)          # 정지 속도를 보내는 시간(초)
        self.declare_parameter('status_timeout', 3.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.policy = StopPolicy(g('stop_level'), g('status_timeout'))
        self.zero_sec = float(g('zero_sec'))
        self.zero_until = 0.0
        self.t_risk = None                               # 정지 반응 시간 측정용 (NF-07)

        self.cmd_pub = self.create_publisher(Twist, g('cmd_vel_topic'), 10)
        self.cancel_cli = self.create_client(CancelGoal, g('patrol_action') + '/_action/cancel_goal')
        self.create_subscription(Risk, '/safe_rover/risk', self.on_risk, 10)
        self.create_subscription(PatrolStatus, '/safe_rover/status', self.on_status, 10)
        self.create_timer(0.05, self.tick)               # 20 Hz로 정지 속도
        self.get_logger().info('위험 시 정지 대기: 등급 {} 이상, 속도 토픽 {}'.format(
            g('stop_level'), g('cmd_vel_topic')))

    def on_status(self, msg):
        prev = self.policy.state
        self.policy.on_status(msg.state, time.time())
        if self.t_risk is not None and prev != PatrolStatus.STATE_PAUSED and msg.state == PatrolStatus.STATE_PAUSED:
            self.get_logger().info('정지 확인: 위험 수신 후 {:.2f}초 만에 PAUSED'.format(time.time() - self.t_risk))
            self.t_risk = None

    def on_risk(self, msg):
        action, why = self.policy.decide(msg.level, time.time())
        if action != 'STOP':
            self.get_logger().info('정지 안 함: {} {} ({})'.format(msg.level, msg.type, why))
            return
        self.get_logger().warn('정지: 등급 {} {} - {} ({})'.format(msg.level, msg.type, msg.description, why))
        self.t_risk = time.time()
        self.zero_until = time.time() + self.zero_sec
        if self.cancel_cli.service_is_ready():
            self.cancel_cli.call_async(CancelGoal.Request())   # goal_id 0, stamp 0 = 모든 목표 취소
        else:
            self.get_logger().warn('순찰 액션 서버 없음 - 정지 속도만 보냄')

    def tick(self):
        if time.time() < self.zero_until:
            self.cmd_pub.publish(Twist())


def main():
    rclpy.init()
    node = RiskStop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
