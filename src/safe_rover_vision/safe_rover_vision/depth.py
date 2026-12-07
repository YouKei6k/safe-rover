"""F-03 깊이로 3차원 위치와 작업자–중장비 거리 계산 (ROS 없이 동작하는 순수 계산).

- 깊이 영상은 컬러 영상에 맞춰 정렬된 것(depth_registration:=true)을 쓴다. 단위는 m.
- 좌표계: 카메라 광학 좌표 (x 오른쪽, y 아래, z 앞)
"""
import math

import numpy as np

MIN_Z, MAX_Z = 0.2, 4.0      # 유효 깊이 (m). DaBai DCW는 약 0.2 m보다 가까우면 값이 없음


def to_meters(depth, encoding):
    """ROS 깊이 영상 배열 -> m 단위 float32 (0 = 값 없음)"""
    d = depth.astype(np.float32)
    if encoding in ('16UC1', 'mono16'):
        d *= 0.001                                    # mm -> m
    d[~np.isfinite(d)] = 0.0
    return d


def box_depth(depth_m, box, shrink=0.25, min_valid=0.1):
    """상자 안쪽(가장자리 shrink 비율 제외)의 유효 깊이 중앙값. 값이 부족하면 None.

    가장자리를 빼는 이유: 상자 테두리에는 뒤쪽 배경 깊이가 섞이기 때문
    """
    h, w = depth_m.shape[:2]
    x1, y1, x2, y2 = box
    bw, bh = x2 - x1, y2 - y1
    ix1 = int(max(0, x1 + shrink * bw))
    ix2 = int(min(w, x2 - shrink * bw))
    iy1 = int(max(0, y1 + shrink * bh))
    iy2 = int(min(h, y2 - shrink * bh))
    if ix2 <= ix1 or iy2 <= iy1:
        return None
    roi = depth_m[iy1:iy2, ix1:ix2]
    valid = roi[(roi > MIN_Z) & (roi < MAX_Z)]
    if valid.size < max(1, min_valid * roi.size):
        return None                                   # 너무 가깝거나(0.2 m 이내) 반사로 값이 거의 없음
    return float(np.median(valid))


def to_point(u, v, z, k):
    """픽셀 (u, v)와 깊이 z -> 카메라 좌표 (x, y, z). k = camera_info.k (3x3을 9개로 편 것)"""
    fx, cx, fy, cy = k[0], k[2], k[4], k[5]
    return ((u - cx) * z / fx, (v - cy) * z / fy, z)


def edge_distance(box_a, za, box_b, zb, k):
    """두 상자의 가장 가까운 가장자리 사이 거리 (m).

    가로: 각 상자의 왼쪽·오른쪽 가장자리를 자기 깊이에서 실제 x로 바꿔 틈을 구함 (겹치면 0)
    앞뒤: 두 물체 표면 깊이의 차이
    거리 = sqrt(가로 틈^2 + 앞뒤 차이^2)
    """
    fx, cx = k[0], k[2]
    ax1, ax2 = (box_a[0] - cx) * za / fx, (box_a[2] - cx) * za / fx
    bx1, bx2 = (box_b[0] - cx) * zb / fx, (box_b[2] - cx) * zb / fx
    gap = max(0.0, bx1 - ax2, ax1 - bx2)
    return math.hypot(gap, za - zb)
