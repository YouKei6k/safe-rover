"""F-08 위험 시 정지: 위험 메시지를 보고 순찰을 멈출지 정한다 (ROS 없이 시험 가능)."""

PATROLLING = 1          # PatrolStatus.STATE_PATROLLING


class StopPolicy:
    """
    stop_level: 이 등급 이상이면 멈춤 (1 = 주의부터, 2 = 위험만)
    status_timeout: 순찰 상태가 이 시간(초) 넘게 안 오면 상태를 모르는 것으로 봄
    """

    def __init__(self, stop_level=1, status_timeout=3.0):
        self.stop_level = int(stop_level)
        self.status_timeout = float(status_timeout)
        self.state = None
        self.state_time = None

    def on_status(self, state, now):
        self.state, self.state_time = int(state), now

    def decide(self, level, now):
        """('STOP' | 'SKIP', 이유)"""
        if level < self.stop_level:
            return 'SKIP', '등급 {} < 정지 기준 {}'.format(level, self.stop_level)
        if self.state_time is None or now - self.state_time > self.status_timeout:
            return 'STOP', '순찰 상태 모름 - 안전하게 정지'
        if self.state != PATROLLING:
            return 'SKIP', '순찰 중 아님(상태 {}) - 기록만'.format(self.state)
        return 'STOP', '순찰 중 위험'
