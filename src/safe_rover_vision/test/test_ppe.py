"""F-02 보호구 판정 단위 시험 (ROS 없이: python3 -m pytest src/safe_rover_vision/test/test_ppe.py)"""
from safe_rover_vision.ppe import PpeTracker, frame_status

P = (150, 40, 300, 330)                                   # 사람 상자


def head(n, c=0.6):
    return (n, c, (210, 40, 250, 62))


def body(n, c=0.6):
    return (n, c, (205, 83, 290, 190))


def test_frame_status():
    assert frame_status(P, [head('helmet'), body('vest')]) == 'OK'
    assert frame_status(P, [head('no_helmet'), body('no_vest')]) == 'NO_PPE'
    assert frame_status(P, [head('no_helmet'), body('vest')]) == 'NO_HELMET'
    assert frame_status(P, [body('no_vest')]) == 'NO_VEST'
    assert frame_status(P, [head('helmet')]) == 'NEED_CHECK'
    assert frame_status(P, []) == 'NEED_CHECK'
    assert frame_status(P, [('no_helmet', 0.4, (500, 40, 540, 62)), body('vest')]) == 'NEED_CHECK'
    assert frame_status(P, [head('helmet', 0.4), head('no_helmet', 0.7), body('vest')]) == 'NO_HELMET'


def test_tracker_confirms_after_n_frames():
    t = PpeTracker(5)
    for _ in range(4):
        assert t.update([P], [body('no_vest')]) == ['NEED_CHECK']
    assert t.update([(152, 41, 301, 331)], [body('no_vest')]) == ['NO_VEST']
    assert t.update([P], [body('vest')]) == ['NO_VEST']          # 한 프레임 흔들림은 무시
    for _ in range(5):
        r = t.update([P], [head('helmet'), body('vest')])
    assert r == ['OK']
    assert t.update([P, (400, 40, 500, 330)], [head('helmet'), body('vest')]) == ['OK', 'NEED_CHECK']
