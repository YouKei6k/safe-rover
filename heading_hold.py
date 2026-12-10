"""Publish map->odom for a robot that starts on a known pose, and cancel gyro drift.

The wheels tell when the robot stands still. Then the map pose is frozen, and whatever heading
change odometry still reports is the gyro bias, which is subtracted during the next drive.
Moving the robot by hand is therefore NOT seen: put it on the start pose and relaunch.
"""
import math
import sys

SETTLE = 1.0  # [s] after the last wheel motion before the robot counts as standing
MIN_WINDOW = 5.0  # [s] standing time needed for a bias estimate
MAX_BIAS = math.radians(0.3)  # [rad/s] more than this is not drift (e.g. the robot was turned by hand)


def wrap(a):
    return math.remainder(a, 2 * math.pi)


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return -c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]


class HeadingHold:
    def __init__(self, start):
        self.pose = start  # robot in map
        self.odom = None
        self.time = None
        self.moved = -math.inf
        self.still = None  # (start time, yaw turned) while standing
        self.bias = 0.0

    def wheels(self, t, moving):
        if moving:
            self.moved = t

    def update(self, t, odom):
        """Take an odometry pose, return map->odom."""
        if self.odom is not None and t > self.time:
            step = compose(inverse(self.odom), odom)
            if t - self.moved > SETTLE:
                begin, turned = self.still or (self.time, 0.0)
                turned += step[2]
                self.still = begin, turned
                if t - begin >= MIN_WINDOW and abs(turned / (t - begin)) < MAX_BIAS:
                    self.bias = turned / (t - begin)
            else:
                self.still = None
                x, y, yaw = compose(self.pose, step)
                self.pose = x, y, wrap(yaw - self.bias * (t - self.time))
        self.odom, self.time = odom, t
        return compose(self.pose, inverse(odom))


def main():
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.duration import Duration
    from rclpy.time import Time
    from tf2_ros import TransformBroadcaster

    hold = HeadingHold(tuple(float(v) for v in sys.argv[1:4]))
    rclpy.init()
    node = rclpy.create_node('heading_hold')
    broadcaster = TransformBroadcaster(node)

    def seconds(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_wheels(msg):
        v = msg.twist.twist
        hold.wheels(seconds(msg), max(abs(v.linear.x), abs(v.linear.y), abs(v.angular.z)) > 1e-3)

    def on_odom(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        x, y, yaw = hold.update(seconds(msg), (p.x, p.y, 2 * math.atan2(q.z, q.w)))
        tf = TransformStamped()
        # Dated slightly ahead, like AMCL does, so that lookups at the newest scan time succeed.
        tf.header.stamp = (Time.from_msg(msg.header.stamp) + Duration(seconds=0.3)).to_msg()
        tf.header.frame_id, tf.child_frame_id = 'map', 'odom'
        tf.transform.translation.x, tf.transform.translation.y = x, y
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        broadcaster.sendTransform(tf)

    node.create_subscription(Odometry, '/odom_raw', on_wheels, 20)
    node.create_subscription(Odometry, '/odom', on_odom, 20)
    node.create_timer(30.0, lambda: node.get_logger().info(
        'map pose x %.2f y %.2f yaw %.1f, gyro bias %.2f deg/min' % (
            hold.pose[0], hold.pose[1], math.degrees(hold.pose[2]), math.degrees(hold.bias) * 60)))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
