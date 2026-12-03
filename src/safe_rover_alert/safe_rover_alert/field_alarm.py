"""Translate SAFE ROVER risk events into field buzzer warnings."""

import rclpy
from rclpy.node import Node
from ros_robot_controller_msgs.msg import BuzzerState
from safe_rover_interfaces.msg import Risk
from std_msgs.msg import String


class FieldAlarm(Node):
    """Play a buzzer pattern when the risk level changes."""

    def __init__(self):
        # ROS 토픽과 부저 패턴을 설정하고, 위험 입력과 재확인 타이머를 준비한다.
        super().__init__('safe_rover_field_alarm')
        self.declare_parameter('risk_topic', '/safe_rover/risk')
        self.declare_parameter('buzzer_topic', '/ros_robot_controller/set_buzzer')
        self.declare_parameter('status_topic', '/safe_rover/alarm_status')
        self.declare_parameter('buzzer_frequency_hz', 2500)
        self.declare_parameter('caution_on_seconds', 0.15)
        self.declare_parameter('caution_off_seconds', 0.15)
        self.declare_parameter('danger_on_seconds', 0.60)
        self.declare_parameter('danger_off_seconds', 0.15)

        self._buzzer_pub = self.create_publisher(
            BuzzerState, self.get_parameter('buzzer_topic').value, 10)
        self._status_pub = self.create_publisher(
            String, self.get_parameter('status_topic').value, 10)
        self._risk_sub = self.create_subscription(
            Risk,
            self.get_parameter('risk_topic').value,
            self._on_risk,
            10,
        )

        self._current_risk = None
        self._last_alarm_level = Risk.LEVEL_NORMAL
        self._last_availability = None
        self.create_timer(0.5, self._retry_pending_alarm)
        self.create_timer(1.0, self._publish_availability)
        self.get_logger().info(
            'Field alarm ready: listening for risk events on %s' %
            self.get_parameter('risk_topic').value)

    def _on_risk(self, risk):
        # 위험 등급을 확인하고 정상 복귀 또는 새 경고 발생을 처리한다.
        level = risk.level
        if level == Risk.LEVEL_NORMAL:
            self._current_risk = None
            self._last_alarm_level = Risk.LEVEL_NORMAL
            return

        if level not in (Risk.LEVEL_CAUTION, Risk.LEVEL_DANGER):
            self.get_logger().warning('Unsupported risk level: %s' % level)
            return

        self._current_risk = risk
        if level != self._last_alarm_level:
            self._try_alarm(risk)

    def _retry_pending_alarm(self):
        # 부저 노드가 늦게 실행된 경우, 위험이 유지되는 동안 연결을 다시 확인한다.
        if (self._current_risk is not None and
                self._current_risk.level != self._last_alarm_level):
            self._try_alarm(self._current_risk)

    def _try_alarm(self, risk):
        # 부저 연결 여부에 따라 경고 패턴을 보내거나 사용할 수 없음 상태를 기록한다.
        level = risk.level
        if self._buzzer_pub.get_subscription_count() == 0:
            return

        msg = BuzzerState()
        msg.freq = int(self.get_parameter('buzzer_frequency_hz').value)
        if level == Risk.LEVEL_CAUTION:
            msg.on_time = float(self.get_parameter('caution_on_seconds').value)
            msg.off_time = float(self.get_parameter('caution_off_seconds').value)
            msg.repeat = 2
            code = 'ALARM_CAUTION'
        else:
            msg.on_time = float(self.get_parameter('danger_on_seconds').value)
            msg.off_time = float(self.get_parameter('danger_off_seconds').value)
            msg.repeat = 3
            code = 'ALARM_DANGER'

        self._buzzer_pub.publish(msg)
        self._last_alarm_level = level
        self.get_logger().warning(
            '%s: type=%s, distance=%.2f m' %
            (code, risk.type, risk.distance))

    def _publish_availability(self):
        # 부저 ROS 토픽 구독 상태를 READY/ALARM_UNAVAILABLE로 1초마다 전달한다.
        # READY는 ROS 연결을 뜻하며 실제 부저 소리는 하드웨어 시험으로 확인해야 한다.
        status = String()
        status.data = (
            'READY' if self._buzzer_pub.get_subscription_count() > 0
            else 'ALARM_UNAVAILABLE'
        )
        self._status_pub.publish(status)

        if status.data != self._last_availability and status.data == 'ALARM_UNAVAILABLE':
            self.get_logger().warning(
                'ALARM_UNAVAILABLE: no subscriber on %s' %
                self.get_parameter('buzzer_topic').value)
        self._last_availability = status.data


def main(args=None):
    """Run the field alarm ROS 2 node."""
    # ROS 2 노드를 시작하고 종료 시 자원을 정리한다.
    rclpy.init(args=args)
    node = FieldAlarm()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
