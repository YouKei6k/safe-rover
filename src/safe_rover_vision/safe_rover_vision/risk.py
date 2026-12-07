"""F-04 위험 등급 판단 (ROS 없이 동작하는 순수 계산).

규칙 (요구사항 F-04 초안):
  - 작업자–중장비 가장자리 거리 0.5 m 이내 -> 위험(PROXIMITY), 0.5~1.0 m -> 주의(PROXIMITY)
  - 보호구 미착용(NO_HELMET, NO_VEST, NO_PPE) -> 주의
  - 확인 필요(NEED_CHECK) -> 등급을 올리지 않고 기록만 (level 0)
  - 여러 항목이면 가장 높은 등급, 같은 사건(등급+유형)은 10초 안에 다시 발행하지 않음
"""
NORMAL, CAUTION, DANGER = 0, 1, 2

# 같은 등급일 때 어떤 유형을 대표로 보낼지 (앞쪽이 우선)
PRIORITY = ['PROXIMITY', 'NO_PPE', 'NO_HELMET', 'NO_VEST', 'NEED_CHECK']

DESC = {
    'NO_HELMET': '안전모 미착용',
    'NO_VEST': '안전조끼 미착용',
    'NO_PPE': '안전모·안전조끼 미착용',
    'NEED_CHECK': '보호구 확인 필요 (가려짐·화면 밖)',
}


class RiskJudge:
    def __init__(self, danger=0.5, caution=1.0, repeat_sec=10.0, prox_frames=2):
        self.danger = float(danger)
        self.caution = float(caution)
        self.repeat_sec = float(repeat_sec)
        self.prox_frames = int(prox_frames)      # 거리 흔들림 방지: 연속 N프레임 기준 안쪽이어야 거리 위험 인정
        self.prox_count = 0
        self.last_sent = {}                      # (level, type) -> 마지막 발행 시각

    def judge(self, persons):
        """persons: [(ppe_status, distance 또는 None), ...] -> (level, type, distance) 또는 None"""
        events = []
        near = [d for _, d in persons if d is not None and d <= self.caution]
        self.prox_count = self.prox_count + 1 if near else 0
        if near and self.prox_count >= self.prox_frames:
            d = min(near)
            events.append((DANGER if d <= self.danger else CAUTION, 'PROXIMITY', d))
        for status, d in persons:
            if status in ('NO_HELMET', 'NO_VEST', 'NO_PPE'):
                events.append((CAUTION, status, -1.0 if d is None else d))
            elif status == 'NEED_CHECK':
                events.append((NORMAL, 'NEED_CHECK', -1.0 if d is None else d))
        if not events:
            return None
        return max(events, key=lambda e: (e[0], -PRIORITY.index(e[1])))

    def should_publish(self, level, rtype, now):
        """같은 사건(등급+유형)은 repeat_sec 안에 다시 보내지 않음. 등급이 바뀌면 바로 보냄."""
        key = (level, rtype)
        if now - self.last_sent.get(key, -1e9) < self.repeat_sec:
            return False
        self.last_sent[key] = now
        return True


def describe(level, rtype, distance):
    if rtype == 'PROXIMITY':
        return '작업자–중장비 {:.2f} m ({})'.format(distance, '위험' if level == DANGER else '주의')
    return DESC.get(rtype, rtype)
