"""Visit the points of patrol_points.yaml: drive, stop, turn toward the next point, drive on.

python3 patrol.py                  one lap a b c d e, then back to the start
python3 patrol.py a b --no-return  only these points
python3 patrol.py --laps 3
Ctrl+C cancels the current motion.
"""
import argparse
import math
import os
import sys
import time

LEG_TIMEOUT = 60.0  # [s]
TRIES = 3  # a leg aborts when somebody stands in the way; wait and try again
RETRY_WAIT = 3.0  # [s]


def route(config, names, laps, back):
    """Return [(name, x, y), ...] in driving order."""
    points = config['points']
    unknown = [n for n in names if n not in points]
    if unknown:
        raise ValueError('unknown point: ' + ', '.join(unknown))
    legs = [(n, *points[n]) for n in names or points] * laps
    if back:
        legs.append(('start', config['start']['x'], config['start']['y']))
    return legs


def turn_to(pose, x, y):
    """Return the signed turn [rad] that makes the robot face (x, y)."""
    return math.remainder(math.atan2(y - pose[1], x - pose[0]) - pose[2], 2 * math.pi)


def look_ahead(path, distance):
    """Return the first path point at least this far from the beginning (else the last one)."""
    return next((p for p in path if math.dist(p, path[0]) >= distance), path[-1])


def main():
    import rclpy
    import yaml
    from action_msgs.msg import GoalStatus
    from nav2_msgs.action import ComputePathToPose, NavigateToPose, Spin
    from rclpy.action import ActionClient
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    parser = argparse.ArgumentParser()
    parser.add_argument('points', nargs='*')
    parser.add_argument('--laps', type=int, default=1)
    parser.add_argument('--no-return', action='store_true')
    args = parser.parse_args()
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'patrol_points.yaml'), encoding='utf-8') as f:
        config = yaml.safe_load(f)
    legs = route(config, args.points, args.laps, not args.no_return)

    # rclpy's own Ctrl+C handler would shut ROS down before the cancel request is sent.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('patrol')
    buf = Buffer()
    listener = TransformListener(buf, node)  # noqa: F841 (must stay referenced)
    drive = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    spin = ActionClient(node, Spin, '/spin')
    plan = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')

    def wait(seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    def pose():
        t = buf.lookup_transform('map', 'base_footprint', Time()).transform
        return t.translation.x, t.translation.y, 2 * math.atan2(t.rotation.z, t.rotation.w)

    def run(client, goal, limit):
        """Run one action; return its result, or None when it failed. Cancels on timeout and Ctrl+C."""
        sent = client.send_goal_async(goal)
        result = None
        try:
            rclpy.spin_until_future_complete(node, sent, timeout_sec=10)
            if sent.done() and not sent.result().accepted:
                return None
            if sent.done():
                result = sent.result().get_result_async()
                rclpy.spin_until_future_complete(node, result, timeout_sec=limit)
        finally:
            if result is None or not result.done():
                rclpy.spin_until_future_complete(node, sent, timeout_sec=5)
                if not sent.done():
                    sys.exit('CANCEL NOT SENT - use the power switch')
                if sent.result().accepted:
                    result = result or sent.result().get_result_async()
                    sent.result().cancel_goal_async()
                    rclpy.spin_until_future_complete(node, result, timeout_sec=5)
                    if not result.done():
                        sys.exit('CANCEL NOT CONFIRMED - use the power switch')
        if result is not None and result.result().status == GoalStatus.STATUS_SUCCEEDED:
            return result.result().result
        return None

    def say(text):
        print('%s  %s  (x %.2f y %.2f yaw %.0f)' % (time.strftime('%H:%M:%S'), text, *pose()[:2], math.degrees(pose()[2])), flush=True)

    def turn_along_path(target):
        """Turn in place toward the planned path, not the point itself: a wall may be in between."""
        found = run(plan, ComputePathToPose.Goal(goal=target), 10)
        if found is None or not found.path.poses:
            return False
        path = [(p.pose.position.x, p.pose.position.y) for p in found.path.poses]
        turn = turn_to(pose(), *look_ahead(path, 0.5))
        if abs(turn) > math.radians(15):
            goal = Spin.Goal(target_yaw=turn)
            goal.time_allowance.sec = 15
            if run(spin, goal, 20) is None:
                say('TURN FAILED, the drive will turn instead')
        return True

    for client, name in ((drive, 'navigate_to_pose'), (spin, 'spin'), (plan, 'compute_path_to_pose')):
        if not client.wait_for_server(timeout_sec=10):
            sys.exit(name + ' NOT READY')
    wait(2)
    say('PATROL ' + ' -> '.join(leg[0] for leg in legs))
    try:
        for name, x, y in legs:
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
            goal.pose.pose.orientation.w = 1.0  # ignored: the launch file accepts any arrival heading
            for attempt in range(1, TRIES + 1):
                if turn_along_path(goal.pose) and run(drive, goal, LEG_TIMEOUT) is not None:
                    break
                say('%s not reached, try %d of %d' % (name, attempt, TRIES))
                wait(RETRY_WAIT)
            else:
                say('STOPPED before ' + name)
                sys.exit(1)
            say('ARRIVED ' + name)
            wait(config['wait'])
        if not args.no_return:
            turn = math.remainder(math.radians(config['start']['yaw']) - pose()[2], 2 * math.pi)
            goal = Spin.Goal(target_yaw=turn)
            goal.time_allowance.sec = 20
            if run(spin, goal, 25) is None:
                say('FINAL TURN FAILED')
                sys.exit(1)
    except KeyboardInterrupt:
        say('CANCELED')
        sys.exit(1)
    say('DONE')


if __name__ == '__main__':
    main()
