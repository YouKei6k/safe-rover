"""F-10 관리자 화면 순찰 명령 중계 노드 (patrol_cmd, 12/15).

관리자 화면(rosbridge)이 순찰 액션을 직접 보내면, 목표가 끝나거나 다른 노드(risk_stop)가
취소하는 순간 rosbridge(Humble)의 액션 처리 스레드가 죽는 문제가 있었다
("action client pointer is invalid", 12/15 두 번).
그래서 관리자 화면은 글자 하나만 토픽으로 보내고, 이 노드가 로봇 안에서 액션을 대신 보낸다.

  /safe_rover/patrol_cmd (std_msgs/String) 받는 값
    start  : 순찰 시작 (laps = start_laps, 기본 1 = 한 바퀴 후 출발점 복귀)
    resume : 재개 (같은 목표를 다시 보냄 -> 순찰 노드가 마지막 지점부터 이어감, 12/7 C 방식)
    home   : 출발점 복귀만 (laps -1)
    pause  : 일시 정지 (진행 중인 목표를 모두 취소 -> 순찰 노드 PAUSED)
  /safe_rover/patrol_cmd_result (std_msgs/String) 내보내는 값: 처리 결과 한 줄 (관리자 화면 안내용)

순찰 상태·버튼 잠금은 지금처럼 /safe_rover/status 로 판단한다.
"""
import rclpy
from action_msgs.srv import CancelGoal
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String

from safe_rover_interfaces.action import Patrol


class PatrolCmd(Node):
    def __init__(self):
        super().__init__('safe_rover_patrol_cmd')
        self.declare_parameter('patrol_action', '/safe_rover/patrol')
        self.declare_parameter('start_laps', 1)
        action = self.get_parameter('patrol_action').value
        self.start_laps = int(self.get_parameter('start_laps').value)

        self.client = ActionClient(self, Patrol, action)
        self.cancel_cli = self.create_client(CancelGoal, action + '/_action/cancel_goal')
        self.result_pub = self.create_publisher(String, '/safe_rover/patrol_cmd_result', 10)
        self.create_subscription(String, '/safe_rover/patrol_cmd', self.on_cmd, 10)
        self.get_logger().info('순찰 명령 대기: /safe_rover/patrol_cmd (start / pause / resume / home), 액션 {}'.format(action))

    def say(self, text, warn=False):
        (self.get_logger().warn if warn else self.get_logger().info)(text)
        self.result_pub.publish(String(data=text))

    def on_cmd(self, msg):
        cmd = msg.data.strip().lower()
        if cmd in ('start', 'resume'):
            self.send(self.start_laps, '순찰 시작' if cmd == 'start' else '재개')
        elif cmd == 'home':
            self.send(-1, '출발점 복귀')
        elif cmd == 'pause':
            self.pause()
        else:
            self.say('알 수 없는 명령: {}'.format(msg.data), warn=True)

    def send(self, laps, label):
        if not self.client.server_is_ready():
            self.say('{} 실패: 순찰 노드(/safe_rover/patrol)가 없음'.format(label), warn=True)
            return
        goal = Patrol.Goal(points=[], laps=laps)
        future = self.client.send_goal_async(goal)
        future.add_done_callback(lambda f: self.on_goal(f, label))
        self.get_logger().info('{} 명령 보냄 (laps {})'.format(label, laps))

    def on_goal(self, future, label):
        handle = future.result()
        if handle is None or not handle.accepted:
            self.say('{} 거절됨 (순찰 중이면 먼저 일시 정지)'.format(label), warn=True)
            return
        self.say('{} 시작됨'.format(label))
        handle.get_result_async().add_done_callback(lambda f: self.on_result(f, label))

    def on_result(self, future, label):
        res = future.result()
        if res is None:
            return
        r = res.result
        if r.success:
            self.say('{} 완료 ({}바퀴)'.format(label, r.completed_laps))
        elif r.reason in ('', 'CANCELED'):
            self.say('{} 멈춤 (일시 정지·위험 정지) - 재개 버튼으로 이어서 진행'.format(label))
        else:
            self.say('{} 실패: {}'.format(label, r.reason), warn=True)

    def pause(self):
        if not self.cancel_cli.service_is_ready():
            self.say('일시 정지 실패: 순찰 노드가 없음', warn=True)
            return
        self.cancel_cli.call_async(CancelGoal.Request())    # goal_id 0, stamp 0 = 모든 목표 취소 (risk_stop과 같은 방식)
        self.say('일시 정지 명령 보냄')


def main():
    rclpy.init()
    node = PatrolCmd()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
