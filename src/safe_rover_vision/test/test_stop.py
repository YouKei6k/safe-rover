from safe_rover_vision.stop_policy import StopPolicy


def test_below_level_skips():
    p = StopPolicy(stop_level=1)
    p.on_status(1, 0.0)
    assert p.decide(0, 0.5)[0] == 'SKIP'          # NEED_CHECK(등급 0)은 기록만


def test_patrolling_stops():
    p = StopPolicy(stop_level=1)
    p.on_status(1, 0.0)
    assert p.decide(1, 0.5)[0] == 'STOP'
    assert p.decide(2, 0.5)[0] == 'STOP'


def test_paused_records_only():
    p = StopPolicy(stop_level=1)
    p.on_status(2, 0.0)
    assert p.decide(2, 0.5)[0] == 'SKIP'          # 정지 중 새 위험은 기록만


def test_unknown_status_stops():
    p = StopPolicy(stop_level=1, status_timeout=3.0)
    assert p.decide(1, 10.0)[0] == 'STOP'
    p.on_status(0, 0.0)
    assert p.decide(1, 10.0)[0] == 'STOP'         # 상태가 오래됨


def test_danger_only():
    p = StopPolicy(stop_level=2)
    p.on_status(1, 0.0)
    assert p.decide(1, 0.5)[0] == 'SKIP'
    assert p.decide(2, 0.5)[0] == 'STOP'
