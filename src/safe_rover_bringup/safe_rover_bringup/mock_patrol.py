#!/usr/bin/env python3
"""관리자 화면 순찰 버튼 시험용 가짜 순찰 노드 (로봇은 움직이지 않음).

- /safe_rover/status (PatrolStatus) 2 Hz 발행
- /safe_rover/patrol 액션: 시작하면 P1~P3을 2초마다 바꿔 가며 피드백, 취소하면 PAUSED (마지막 지점 기억)
- 재개(C 방식, 12/7 결정): PAUSED 상태에서 새 목표를 받으면 마지막 지점·바퀴부터 이어감
실행: ros2 run safe_rover_bringup mock_patrol  (또는 demo.launch.py patrol:=mock)
"""
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from safe_rover_interfaces.action import Patrol
from safe_rover_interfaces.msg import PatrolStatus

POINTS = ['P1', 'P2', 'P3']


class MockPatrol(Node):
    def __init__(self):
        super().__init__('mock_patrol')
        cb = ReentrantCallbackGroup()
        self.state, self.point, self.lap = PatrolStatus.STATE_IDLE, '', 0
        self.idx = 0                      # 다음에 갈 지점 번호 (일시 정지 후 이어가기용)
        self.pub = self.create_publisher(PatrolStatus, '/safe_rover/status', 10)
        self.create_timer(0.5, self.publish_status, callback_group=cb)
        ActionServer(self, Patrol, '/safe_rover/patrol', self.execute,
                     goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=cb)
        self.get_logger().info('가짜 순찰 노드 시작 (로봇은 움직이지 않음)')

    def publish_status(self):
        m = PatrolStatus()
        m.header.stamp = self.get_clock().now().to_msg()
        m.state, m.current_point, m.current_lap = self.state, self.point, self.lap
        self.pub.publish(m)

    def on_goal(self, goal):
        self.get_logger().info('순찰 목표 받음: points={} laps={}'.format(list(goal.points), goal.laps))
        return GoalResponse.ACCEPT

    def execute(self, gh):
        if self.state == PatrolStatus.STATE_PAUSED:
            self.get_logger().info('재개: {} 바퀴 {}부터 이어감'.format(POINTS[self.idx % len(POINTS)], self.lap))
        else:
            self.idx, self.lap = 0, 0
            self.get_logger().info('새 순찰 시작')
        self.state = PatrolStatus.STATE_PATROLLING
        laps = gh.request.laps
        fb = Patrol.Feedback()
        while rclpy.ok():
            if gh.is_cancel_requested:
                gh.canceled()
                self.state = PatrolStatus.STATE_PAUSED
                self.get_logger().info('취소 받음 -> PAUSED')
                return Patrol.Result(success=False, reason='CANCELED', completed_laps=self.lap)
            self.point = POINTS[self.idx % len(POINTS)]
            fb.current_point, fb.current_lap, fb.state = self.point, self.lap, self.state
            gh.publish_feedback(fb)
            self.get_logger().info('피드백: {} (바퀴 {})'.format(self.point, self.lap))
            self.idx += 1
            if self.idx % len(POINTS) == 0:
                self.lap += 1
                if laps and self.lap >= laps:
                    break
            for _ in range(20):           # 2초, 취소를 빨리 받도록 잘게 나눔
                if gh.is_cancel_requested:
                    break
                time.sleep(0.1)
        gh.succeed()
        self.state = PatrolStatus.STATE_DONE
        return Patrol.Result(success=True, reason='', completed_laps=self.lap)


def main():
    rclpy.init()
    node = MockPatrol()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
