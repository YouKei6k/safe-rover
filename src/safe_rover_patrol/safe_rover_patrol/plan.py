"""순찰 순서 계산 (ROS 없이 시험 가능).

지점 [P1, P2, ...]을 차례로 돌고 한 바퀴가 끝나면 lap += 1.
일시 정지(PAUSED) 뒤 새 목표를 받으면 기억한 idx·lap부터 이어감 (12/7 C 방식).
"""


class PatrolPlan:
    def __init__(self, names):
        if not names:
            raise ValueError('순찰 지점이 없음')
        self.names = list(names)
        self.idx = 0          # 다음에 갈 지점 번호(0부터, 바퀴와 상관없이 계속 증가)
        self.lap = 0

    def reset(self):
        self.idx, self.lap = 0, 0

    @property
    def current(self):
        return self.names[self.idx % len(self.names)]

    def advance(self):
        """지금 지점 감시를 마쳤을 때 호출. 한 바퀴가 끝났으면 True."""
        self.idx += 1
        if self.idx % len(self.names) == 0:
            self.lap += 1
            return True
        return False

    def finished(self, laps):
        return laps > 0 and self.lap >= laps


def select_points(all_names, wanted):
    """목표의 points(비어 있으면 전부)를 설정된 지점 중에서 고름. 모르는 이름은 ValueError."""
    if not wanted:
        return list(all_names)
    unknown = [w for w in wanted if w not in all_names]
    if unknown:
        raise ValueError('모르는 지점: {}'.format(', '.join(unknown)))
    return list(wanted)
