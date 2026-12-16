"""SAFE ROVER 순찰 노드 (F-06, F-08 연동).

- 액션 서버 /safe_rover/patrol (Patrol): 설정된 지점을 Nav2(/navigate_to_pose)로 차례로 돌며
  지점마다 팔 PATROL → watch_sec초 감시 → 팔 HOME → 다음 지점. laps 바퀴 뒤 복귀 지점(HOME)으로 돌아가 DONE.
- /safe_rover/status (PatrolStatus) 2 Hz 발행
- 취소(관리자 일시 정지, risk_stop 위험 정지): Nav2 목표 취소 → 그 자리에서 멈춤 → PAUSED, 지점·바퀴 기억
- PAUSED에서 새 목표를 받으면 기억한 지점부터 이어감(재개), IDLE·DONE·ERROR에서 받으면 처음부터
지점 좌표는 config/points.yaml (팀원 1이 SLAM 지도에서 정한 값)
"""
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose, Spin
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from safe_rover_interfaces.action import Patrol
from safe_rover_interfaces.msg import PatrolStatus
from safe_rover_interfaces.srv import SetArmPose

from .plan import PatrolPlan, select_points

S = PatrolStatus


class PatrolNode(Node):
    def __init__(self):
        super().__init__('safe_rover_patrol')
        self.declare_parameter('point_names', ['P1', 'P2'])
        self.declare_parameter('point_x', [0.0, 0.0])
        self.declare_parameter('point_y', [0.0, 0.0])
        self.declare_parameter('point_yaw_deg', [0.0, 0.0])     # 지점에서 바라볼 방향(감시 방향)
        self.declare_parameter('home_xy_yaw', [0.0, 0.0, 0.0])   # 복귀 지점 x, y, yaw(도)
        self.declare_parameter('frame', 'map')
        self.declare_parameter('watch_sec', 5.0)                 # 지점에서 감시하는 시간
        self.declare_parameter('nav_timeout', 60.0)              # 한 지점까지 이 시간 안에 못 가면 NAV_FAILED
        self.declare_parameter('nav_retries', 1)                 # 이동 실패 시 같은 지점 재시도 횟수(12/15, d→e 간헐 실패)
        self.declare_parameter('use_arm', True)
        self.declare_parameter('return_home', True)              # laps를 다 돌면 복귀 지점으로
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        names, xs, ys, yaws = g('point_names'), g('point_x'), g('point_y'), g('point_yaw_deg')
        if not (len(names) == len(xs) == len(ys) == len(yaws)):
            raise ValueError('point_names / point_x / point_y / point_yaw_deg 개수가 다름')
        self.points = {n: (float(x), float(y), float(w)) for n, x, y, w in zip(names, xs, ys, yaws)}
        self.all_names = list(names)
        hx = g('home_xy_yaw')
        self.home = (float(hx[0]), float(hx[1]), float(hx[2]))
        self.frame = g('frame')
        self.watch_sec = float(g('watch_sec'))
        self.nav_timeout = float(g('nav_timeout'))
        self.nav_retries = int(self.get_parameter('nav_retries').value)
        self.use_arm = bool(g('use_arm'))
        self.return_home = bool(g('return_home'))

        self.state, self.point_name, self.error = S.STATE_IDLE, '', ''
        self.plan = PatrolPlan(self.all_names)
        self.plan_names = list(self.all_names)
        self.at_point = False            # 지금 지점에 도착해 감시 중인지 (재개 시 다음 지점으로)

        cb = ReentrantCallbackGroup()
        self.status_pub = self.create_publisher(PatrolStatus, '/safe_rover/status', 10)
        self.create_timer(0.5, self.publish_status, callback_group=cb)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=cb)
        self.spin = ActionClient(self, Spin, 'spin', callback_group=cb)   # Nav2 behavior_server 제자리 회전
        self.yaw = None                  # Nav2 이동 피드백의 현재 방향(rad, map 기준)
        self.arm = self.create_client(SetArmPose, '/safe_rover/set_arm_pose', callback_group=cb)
        ActionServer(self, Patrol, '/safe_rover/patrol', self.execute, goal_callback=self.on_goal,
                     cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cb)
        self.get_logger().info('순찰 노드 대기: 지점 {} / 복귀 {} / 감시 {:.0f}초'.format(
            ', '.join('{}({:.2f},{:.2f})'.format(n, *self.points[n][:2]) for n in self.all_names),
            '({:.2f},{:.2f})'.format(*self.home[:2]), self.watch_sec))

    # ---------- 상태 ----------
    def publish_status(self):
        m = PatrolStatus()
        m.header.stamp = self.get_clock().now().to_msg()
        m.state, m.current_point, m.current_lap, m.error_code = self.state, self.point_name, self.plan.lap, self.error
        self.status_pub.publish(m)

    def feedback(self, gh):
        fb = Patrol.Feedback()
        fb.current_point, fb.current_lap, fb.state = self.point_name, self.plan.lap, self.state
        gh.publish_feedback(fb)

    def on_goal(self, goal):
        if self.state == S.STATE_PATROLLING:
            self.get_logger().warn('이미 순찰 중이라 새 목표 거절')
            return GoalResponse.REJECT
        try:
            select_points(self.all_names, list(goal.points))
        except ValueError as e:
            self.get_logger().warn('목표 거절: {}'.format(e))
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    # ---------- 도구 ----------
    def wait(self, future, timeout, gh=None):
        """future가 끝날 때까지 기다림. 취소 요청이 오면 'cancel', 시간 초과면 'timeout'."""
        t0 = time.time()
        while rclpy.ok() and not future.done():
            if gh is not None and gh.is_cancel_requested:
                return 'cancel'
            if time.time() - t0 > timeout:
                return 'timeout'
            time.sleep(0.05)
        return 'done'

    def set_arm(self, pose):
        if not self.use_arm:
            return True
        if not self.arm.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('팔 자세 서비스 없음 (/safe_rover/set_arm_pose)')
            return False
        req = SetArmPose.Request()
        req.pose = pose
        fut = self.arm.call_async(req)
        if self.wait(fut, 6.0) != 'done' or not fut.result().success:
            self.get_logger().warn('팔 {} 실패'.format(pose))
            return False
        return True

    def pose_msg(self, x, y, yaw_deg):
        p = PoseStamped()
        p.header.frame_id = self.frame
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z = math.sin(math.radians(yaw_deg) / 2.0)
        p.pose.orientation.w = math.cos(math.radians(yaw_deg) / 2.0)
        return p

    def go(self, xyyaw, gh):
        """Nav2로 이동. 'ok' / 'cancel' / 'fail'."""
        if not self.nav.wait_for_server(timeout_sec=3.0):
            self.get_logger().error('Nav2(/navigate_to_pose)가 없음')
            return 'fail'
        goal = NavigateToPose.Goal()
        goal.pose = self.pose_msg(*xyyaw)
        send = self.nav.send_goal_async(goal, feedback_callback=self.on_nav_feedback)
        # 12/16: Nav2가 바쁘면 목표 수락 응답이 5초를 넘김 → 실패로 처리한 뒤 늦게 수락돼 로봇이 따로 움직이던 문제
        # → 15초까지 기다리고, 그래도 늦게 수락되면 그 목표는 바로 취소
        r = self.wait(send, 15.0, gh)
        if r != 'done':
            send.add_done_callback(self._cancel_late_goal)
            if r == 'cancel':
                return 'cancel'
            self.get_logger().warn('Nav2 목표 수락 응답 없음(15초)')
            return 'fail'
        if not send.result().accepted:
            self.get_logger().warn('Nav2가 목표를 거절함')
            return 'fail'
        nav_gh = send.result()
        res = nav_gh.get_result_async()
        r = self.wait(res, self.nav_timeout, gh)
        if r != 'done':
            nav_gh.cancel_goal_async()          # 위험 정지·일시 정지·시간 초과 → Nav2 목표 취소(로봇 멈춤)
            return 'cancel' if r == 'cancel' else 'fail'
        status = res.result().status
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().warn('Nav2 이동 결과: {} (4 성공, 5 취소, 6 중단=경로·장애물 문제)'.format(status))
            return 'fail'
        return 'ok'

    def _cancel_late_goal(self, future):
        h = future.result()
        if h is not None and h.accepted:
            h.cancel_goal_async()

    def pause(self, gh):
        gh.canceled()
        self.state = S.STATE_PAUSED
        self.get_logger().info('일시 정지(PAUSED): 다음 {} 바퀴 {}'.format(
            self.plan.names[(self.plan.idx + (1 if self.at_point else 0)) % len(self.plan.names)], self.plan.lap))
        if self.at_point:                      # 감시 중에 멈췄으면 재개 때 다음 지점으로
            self.plan.advance()
            self.at_point = False
        return Patrol.Result(success=False, reason='CANCELED', completed_laps=self.plan.lap)

    def on_nav_feedback(self, msg):
        q = msg.feedback.current_pose.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def turn_to(self, yaw_deg, gh):
        """도착 뒤 제자리 회전으로 방향 맞추기. Nav2는 도착 방향을 검사하지 않음(yaw_goal_tolerance 6.28).
        회전을 못 해도 위치는 도착했으니 경고만 하고 'ok'. 취소되면 'cancel'."""
        if self.yaw is None or not self.spin.wait_for_server(timeout_sec=3.0):
            self.get_logger().warn('방향 맞추기 생략 (현재 방향 모름 또는 /spin 없음)')
            return 'ok'
        d = math.remainder(math.radians(yaw_deg) - self.yaw, 2.0 * math.pi)
        if abs(d) < 0.25:                      # 약 15도 이내면 돌지 않음
            return 'ok'
        goal = Spin.Goal()
        goal.target_yaw = d
        goal.time_allowance.sec = 20
        send = self.spin.send_goal_async(goal)
        if self.wait(send, 5.0) != 'done' or not send.result().accepted:
            self.get_logger().warn('방향 맞추기 거절됨 (/spin)')
            return 'ok'
        spin_gh = send.result()
        if self.wait(spin_gh.get_result_async(), 25.0, gh) == 'cancel':
            spin_gh.cancel_goal_async()
            return 'cancel'
        self.get_logger().info('방향 맞추기: {:.0f}도 회전'.format(math.degrees(d)))
        # 12/15: 현재 방향은 Nav2 이동 피드백으로만 갱신됨 → 회전 뒤에도 옛 값이 남아,
        # 이미 출발점에 있을 때 '출발점 복귀'를 누르면 또 돌던 문제(120도). 회전한 방향으로 갱신
        self.yaw = math.radians(yaw_deg)
        return 'ok'

    def go_home(self, gh):
        """관리자 화면 '출발점 복귀' 버튼(laps -1): 순찰 없이 복귀 지점으로만 이동"""
        self.state, self.error, self.point_name = S.STATE_PATROLLING, '', 'HOME'
        self.set_arm('HOME')
        self.feedback(gh)
        r = self.go(self.home, gh)
        if r == 'ok':
            r = self.turn_to(self.home[2], gh)   # 다음 순찰 때 바로 출발하도록 복귀 방향(앞쪽)으로
        if r == 'cancel':
            gh.canceled()
            self.state = S.STATE_IDLE
            self.get_logger().info('출발점 복귀 취소')
            return Patrol.Result(success=False, reason='CANCELED', completed_laps=0)
        if r == 'fail':
            self.state, self.error = S.STATE_ERROR, 'NAV_FAILED'
            gh.abort()
            self.get_logger().error('출발점 복귀 실패(NAV_FAILED)')
            return Patrol.Result(success=False, reason='NAV_FAILED', completed_laps=0)
        self.state = S.STATE_DONE
        gh.succeed()
        self.get_logger().info('출발점 복귀 완료')
        return Patrol.Result(success=True, reason='', completed_laps=0)

    # ---------- 순찰 ----------
    def go_retry(self, xyyaw, gh):
        """go()가 실패하면 1초 쉬고 nav_retries번까지 다시 보냄. 'ok' / 'cancel' / 'fail'"""
        r = self.go(xyyaw, gh)
        for i in range(self.nav_retries):
            if r != 'fail':
                break
            self.get_logger().warn('{} 이동 실패 → 1초 뒤 다시 시도 ({}/{})'.format(self.point_name, i + 1, self.nav_retries))
            t0 = time.time()
            while time.time() - t0 < 1.0:
                if gh.is_cancel_requested:
                    return 'cancel'
                time.sleep(0.1)
            r = self.go(xyyaw, gh)
        return r

    def execute(self, gh):
        laps = gh.request.laps
        if laps < 0:
            return self.go_home(gh)
        names = select_points(self.all_names, list(gh.request.points))
        if self.state == S.STATE_PAUSED and names == self.plan_names:
            self.get_logger().info('재개: {} 바퀴 {}부터'.format(self.plan.current, self.plan.lap))
        else:
            self.plan, self.plan_names = PatrolPlan(names), names
            self.get_logger().info('새 순찰: {} / {}'.format(', '.join(names), '{}바퀴'.format(laps) if laps else '취소할 때까지'))
        self.state, self.error, self.at_point = S.STATE_PATROLLING, '', False
        fails = 0                              # 연속 이동 실패 수 (모든 지점이 실패하면 ERROR)

        while rclpy.ok():
            if gh.is_cancel_requested:
                return self.pause(gh)
            if self.plan.finished(laps):
                break
            self.point_name = self.plan.current
            self.feedback(gh)
            self.set_arm('HOME')
            r = self.go_retry(self.points[self.point_name], gh)
            if r == 'cancel':
                return self.pause(gh)
            if r == 'fail':
                self.error, fails = 'NAV_FAILED', fails + 1
                self.get_logger().warn('{} 이동 실패(NAV_FAILED) → 다음 지점'.format(self.point_name))
                self.plan.advance()
                if fails >= len(self.plan.names):
                    self.state = S.STATE_ERROR
                    gh.abort()
                    self.get_logger().error('모든 지점 이동 실패 → ERROR (Nav2·지도·위치 확인)')
                    return Patrol.Result(success=False, reason='NAV_FAILED', completed_laps=self.plan.lap)
                continue
            fails = 0
            self.error, self.at_point = '', True
            if not self.set_arm('PATROL'):
                self.error = 'ARM_POSE_FAILED'
            self.get_logger().info('{} 도착, {:.0f}초 감시'.format(self.point_name, self.watch_sec))
            t0 = time.time()
            while time.time() - t0 < self.watch_sec:
                if gh.is_cancel_requested:
                    return self.pause(gh)
                time.sleep(0.1)
            self.at_point = False
            self.plan.advance()

        self.set_arm('HOME')
        if self.return_home:
            self.point_name = 'HOME'
            self.feedback(gh)
            r = self.go_retry(self.home, gh)
            if r == 'ok':
                r = self.turn_to(self.home[2], gh)   # 다음 순찰 때 바로 출발하도록 복귀 방향(앞쪽)으로
            if r == 'cancel':
                return self.pause(gh)
        self.state = S.STATE_DONE
        gh.succeed()
        self.get_logger().info('순찰 완료: {}바퀴'.format(self.plan.lap))
        return Patrol.Result(success=True, reason='', completed_laps=self.plan.lap)


def main():
    rclpy.init()
    node = PatrolNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
