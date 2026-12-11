import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'launch'))
from patrol import look_ahead, route, turn_to  # noqa: E402

CONFIG = {'start': {'x': 1.9, 'y': -0.6, 'yaw': 90}, 'points': {'a': [0, 1], 'b': [2, 3]}}


def test_route():
    assert [leg[0] for leg in route(CONFIG, [], 2, True)] == ['a', 'b', 'a', 'b', 'start']
    assert route(CONFIG, ['b'], 1, False) == [('b', 2, 3)]
    with pytest.raises(ValueError):
        route(CONFIG, ['x'], 1, False)


def test_turn_takes_the_short_way():
    assert math.degrees(turn_to((0, 0, math.radians(170)), -1, -0.2)) == pytest.approx(21.31, abs=0.01)


def test_look_ahead():
    path = [(0, 0), (0, 0.3), (0, 0.6), (1, 0.6)]
    assert look_ahead(path, 0.5) == (0, 0.6)
    assert look_ahead(path[:2], 0.5) == (0, 0.3)
