"""F-04 위험 등급 단위 시험 (ROS 없이: python3 -m pytest src/safe_rover_vision/test/test_risk.py)"""
from safe_rover_vision.risk import CAUTION, DANGER, NORMAL, RiskJudge, describe


def test_levels():
    j = RiskJudge(prox_frames=1)
    assert j.judge([('OK', 0.4)]) == (DANGER, 'PROXIMITY', 0.4)
    assert j.judge([('OK', 0.8)]) == (CAUTION, 'PROXIMITY', 0.8)
    assert j.judge([('OK', 1.5)]) is None
    assert j.judge([('NO_HELMET', None)]) == (CAUTION, 'NO_HELMET', -1.0)
    assert j.judge([('NEED_CHECK', None)]) == (NORMAL, 'NEED_CHECK', -1.0)
    assert j.judge([]) is None


def test_highest_level_wins():
    j = RiskJudge(prox_frames=1)
    assert j.judge([('NO_PPE', 0.3)]) == (DANGER, 'PROXIMITY', 0.3)          # 위험 > 주의
    assert j.judge([('NO_PPE', 0.8)])[:2] == (CAUTION, 'PROXIMITY')           # 같은 주의면 거리 우선
    assert j.judge([('NO_VEST', None), ('NO_PPE', None)])[1] == 'NO_PPE'
    assert j.judge([('OK', 0.9), ('OK', 0.45)]) == (DANGER, 'PROXIMITY', 0.45)  # 가장 가까운 사람


def test_proximity_needs_consecutive_frames():
    j = RiskJudge(prox_frames=2)
    assert j.judge([('OK', 0.4)]) is None          # 1프레임만으로는 인정 안 함
    assert j.judge([('OK', 0.4)])[0] == DANGER
    assert j.judge([('OK', 1.5)]) is None          # 멀어지면 다시 처음부터
    assert j.judge([('OK', 0.4)]) is None


def test_repeat_suppression():
    j = RiskJudge(repeat_sec=10)
    assert j.should_publish(DANGER, 'PROXIMITY', 100.0)
    assert not j.should_publish(DANGER, 'PROXIMITY', 105.0)
    assert j.should_publish(CAUTION, 'PROXIMITY', 105.0)      # 등급이 바뀌면 바로
    assert j.should_publish(DANGER, 'PROXIMITY', 110.5)


def test_describe():
    assert describe(DANGER, 'PROXIMITY', 0.42) == '작업자–중장비 0.42 m (위험)'
    assert describe(CAUTION, 'NO_HELMET', -1) == '안전모 미착용'
