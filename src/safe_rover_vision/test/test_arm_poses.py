import pytest

from safe_rover_vision.arm_poses import servo_targets


def test_patrol():
    name, t = servo_targets('patrol')
    assert name == 'PATROL'
    assert t == [(1, 500), (2, 600), (3, 250), (4, 317), (5, 500)]


def test_home():
    assert servo_targets(' HOME ')[1][2] == (3, 15)


def test_unknown():
    with pytest.raises(ValueError):
        servo_targets('UP')


def test_custom_table():
    name, t = servo_targets('PATROL', {'PATROL': [1, 2, 3, 4, 5]})
    assert t[4] == (5, 5)
