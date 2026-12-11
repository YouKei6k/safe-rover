import pytest

from safe_rover_patrol.plan import PatrolPlan, select_points


def test_order_and_laps():
    p = PatrolPlan(['P1', 'P2'])
    assert p.current == 'P1'
    assert p.advance() is False and p.current == 'P2'
    assert p.advance() is True and p.lap == 1 and p.current == 'P1'
    assert p.finished(1) and not p.finished(0)


def test_resume_keeps_position():
    p = PatrolPlan(['P1', 'P2'])
    p.advance()
    idx, lap = p.idx, p.lap        # 일시 정지 때 그대로 둠
    assert (p.current, idx, lap) == ('P2', 1, 0)


def test_select_points():
    assert select_points(['P1', 'P2'], []) == ['P1', 'P2']
    assert select_points(['P1', 'P2'], ['P2']) == ['P2']
    with pytest.raises(ValueError):
        select_points(['P1', 'P2'], ['P9'])


def test_empty():
    with pytest.raises(ValueError):
        PatrolPlan([])
