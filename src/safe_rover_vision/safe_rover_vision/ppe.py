"""F-02 보호구 착용 판정 (ROS 없이 동작하는 순수 계산).

한 프레임의 탐지 결과에서 사람마다 안전모·조끼 상태를 정하고,
같은 사람이 연속 N프레임 같은 판정일 때만 확정한다 (흔들림 방지).

판정 값 (Detection.ppe_status):
  OK, NO_HELMET, NO_VEST, NO_PPE, NEED_CHECK
"""
from collections import deque

HELMET_YES, HELMET_NO = 'helmet', 'no_helmet'
VEST_YES, VEST_NO = 'vest', 'no_vest'


def _center(b):
    return ((b[0] + b[2]) / 2.0, (b[1] + b[3]) / 2.0)


def _iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def _pick(items, region, yes, no):
    """region 안에 중심이 있는 yes/no 상자 중 신뢰도가 가장 높은 것. 'yes' / 'no' / None"""
    x1, y1, x2, y2 = region
    best = None
    for name, conf, box in items:
        if name not in (yes, no):
            continue
        cx, cy = _center(box)
        if x1 <= cx <= x2 and y1 <= cy <= y2 and (best is None or conf > best[1]):
            best = (name, conf)
    if best is None:
        return None
    return 'yes' if best[0] == yes else 'no'


def frame_status(person, items, head_ratio=0.33):
    """사람 상자 하나의 이번 프레임 판정.

    person: (x1, y1, x2, y2)
    items : [(class_name, confidence, (x1, y1, x2, y2)), ...]  보호구 상자들
    """
    x1, y1, x2, y2 = person
    w, h = x2 - x1, y2 - y1
    mx = 0.1 * w                                         # 상자 경계 여유
    head = (x1 - mx, y1 - 0.05 * h, x2 + mx, y1 + head_ratio * h)    # 위쪽 1/3 = 머리
    body = (x1 - mx, y1 + 0.15 * h, x2 + mx, y1 + 0.75 * h)          # 어깨~허리 = 조끼
    helmet = _pick(items, head, HELMET_YES, HELMET_NO)
    vest = _pick(items, body, VEST_YES, VEST_NO)
    # 머리가 화면 위로 잘리면 안전모 상자가 없음(None) -> 아래에서 NEED_CHECK 또는 조끼만으로 판정

    if helmet == 'yes' and vest == 'yes':
        return 'OK'
    if helmet == 'no' and vest == 'no':
        return 'NO_PPE'
    if helmet == 'no' and vest in ('yes', None):
        return 'NO_HELMET'
    if vest == 'no' and helmet in ('yes', None):
        return 'NO_VEST'
    return 'NEED_CHECK'                                  # 보호구 상자를 못 찾음 (가려짐, 잘림, 멀리 있음)


class PpeTracker:
    """사람을 프레임 사이에 이어 붙이고(IoU), 연속 N프레임 같은 판정이면 확정."""

    def __init__(self, confirm_frames=5, iou_match=0.3, max_missed=5):
        self.n = int(confirm_frames)
        self.iou_match = iou_match
        self.max_missed = max_missed
        self.tracks = []          # {'box', 'hist': deque, 'confirmed', 'missed'}

    def update(self, persons, items, **kw):
        """persons: [(x1,y1,x2,y2), ...] -> 같은 순서의 확정 판정 리스트"""
        statuses = [frame_status(p, items, **kw) for p in persons]
        used, out = set(), []
        for box, st in zip(persons, statuses):
            best, best_iou = None, self.iou_match
            for i, t in enumerate(self.tracks):
                if i in used:
                    continue
                v = _iou(box, t['box'])
                if v >= best_iou:
                    best, best_iou = i, v
            if best is None:
                self.tracks.append({'box': box, 'hist': deque(maxlen=self.n), 'confirmed': 'NEED_CHECK', 'missed': 0})
                best = len(self.tracks) - 1
            t = self.tracks[best]
            used.add(best)
            t['box'], t['missed'] = box, 0
            t['hist'].append(st)
            if len(t['hist']) == self.n and len(set(t['hist'])) == 1:
                t['confirmed'] = st
            out.append(t['confirmed'])
        for i, t in enumerate(self.tracks):
            if i not in used:
                t['missed'] += 1
        self.tracks = [t for t in self.tracks if t['missed'] <= self.max_missed]
        return out
