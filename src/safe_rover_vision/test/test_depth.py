"""F-03 깊이·거리 계산 단위 시험 (ROS 없이: python3 -m pytest src/safe_rover_vision/test/test_depth.py)"""
import math

import numpy as np

from safe_rover_vision.depth import box_depth, edge_distance, to_meters, to_point

K = [500.0, 0.0, 320.0, 0.0, 500.0, 180.0, 0.0, 0.0, 1.0]   # fx, cx, fy, cy (640x360 가정)


def test_to_meters_mm():
    d = to_meters(np.array([[1500, 0]], dtype=np.uint16), '16UC1')
    assert abs(d[0, 0] - 1.5) < 1e-6 and d[0, 1] == 0.0


def test_box_depth_median_ignores_edges_and_holes():
    d = np.full((360, 640), 3.0, np.float32)        # 배경 3 m
    d[50:330, 150:300] = 1.5                         # 사람 1.5 m
    d[100:120, 200:220] = 0.0                        # 값 없는 구멍
    assert abs(box_depth(d, (140, 40, 310, 340)) - 1.5) < 1e-6   # 테두리에 배경이 섞여도 1.5


def test_box_depth_too_close_returns_none():
    d = np.zeros((360, 640), np.float32)             # 0.2 m 이내 -> 값 없음
    assert box_depth(d, (100, 100, 200, 200)) is None


def test_to_point_center():
    x, y, z = to_point(320, 180, 2.0, K)
    assert (x, y, z) == (0.0, 0.0, 2.0)
    x, _, _ = to_point(570, 180, 2.0, K)             # 250 px 오른쪽, 2 m -> 1 m
    assert abs(x - 1.0) < 1e-9


def test_edge_distance_side_by_side():
    # 같은 깊이 2 m, 사람 오른쪽 가장자리 x=300, 중장비 왼쪽 가장자리 x=400 -> 100 px * 2 / 500 = 0.4 m
    assert abs(edge_distance((150, 0, 300, 300), 2.0, (400, 0, 500, 300), 2.0, K) - 0.4) < 1e-9


def test_edge_distance_overlap_uses_depth_gap():
    # 화면에서 겹치면 가로 틈 0 -> 앞뒤 차이만
    assert abs(edge_distance((150, 0, 350, 300), 1.5, (300, 0, 500, 300), 2.1, K) - 0.6) < 1e-9


def test_edge_distance_both():
    d = edge_distance((150, 0, 300, 300), 2.0, (400, 0, 500, 300), 2.3, K)
    gap = (400 - 320) * 2.3 / 500 - (300 - 320) * 2.0 / 500
    assert abs(d - math.hypot(gap, 0.3)) < 1e-9
