import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'launch'))
from heading_hold import HeadingHold, compose, inverse  # noqa: E402

START = (1.90, -2.10, math.pi / 2)


def drive(hold, plan, bias):
    """Run (seconds, v, w) steps through drifting odometry; return the true and the estimated pose."""
    dt = 1 / 30
    true, odom, t = START, (0.0, 0.0, 0.0), 0.0
    tf = hold.update(t, odom)
    for seconds, v, w in plan:
        for _ in range(round(seconds / dt)):
            t += dt
            true = compose(true, (v * dt, 0.0, w * dt))
            odom = compose(odom, (v * dt, 0.0, (w + bias) * dt))
            hold.wheels(t, bool(v or w))
            tf = hold.update(t, odom)
    return true, compose(tf, odom)


def test_drift_is_cancelled_standing_and_driving():
    plan = [(120, 0, 0), (20, 0.15, 0), (3, 0.1, 0.5), (60, 0, 0), (15, 0.15, 0), (4, 0, -0.6), (30, 0, 0)]
    true, est = drive(HeadingHold(START), plan, math.radians(-2.26 / 60))
    assert math.dist(true[:2], est[:2]) < 0.01
    assert abs(math.remainder(true[2] - est[2], 2 * math.pi)) < math.radians(0.2)


def test_turning_by_hand_is_not_learned_as_bias():
    hold = HeadingHold(START)
    drive(hold, [(10, 0, 0)], math.radians(5))
    assert hold.bias == 0.0


def test_inverse():
    assert all(abs(v) < 1e-12 for v in compose(START, inverse(START)))
