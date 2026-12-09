"""팔 자세 표 (ROS 없이 시험 가능). 서보 1~5번 펄스 값."""

POSES = {
    'PATROL': [500, 600, 250, 317, 500],   # 감시 자세 (12/2 확정, 1단계에서 약 10도 위)
    'HOME': [500, 765, 15, 150, 500],      # 주행 자세
}


def servo_targets(name, poses=None):
    """자세 이름 -> [(서보 id, 펄스)]. 모르는 이름이면 ValueError."""
    table = poses or POSES
    key = str(name).strip().upper()
    if key not in table:
        raise ValueError('모르는 자세: {} (가능: {})'.format(name, ', '.join(sorted(table))))
    vals = table[key]
    if len(vals) != 5:
        raise ValueError('{} 자세 값은 5개여야 함: {}'.format(key, vals))
    return key, [(i + 1, int(v)) for i, v in enumerate(vals)]
