#!/usr/bin/env python3
"""Keep the mapper's velocity commands in a range the motors follow smoothly.

Two stages, one before and one after the Nav2 collision monitor:

  cmd_vel_smoothed -> [floor] -> cmd_vel_shaped -> collision_monitor -> cmd_vel_checked -> [deadband] -> cmd_vel

floor:    |v| < V_STOP is a stop (or a turn in place); other slow speeds are raised to V_MIN and fast ones
          capped at V_MAX. The turn rate is scaled with v so the robot follows the same curve.
deadband: the collision monitor scales commands down near obstacles; only near-zero leftovers are
          zeroed here, never raised, so its slow-down and stop still work.
"""
import math

V_STOP = 0.03    # below this the linear command is treated as zero
V_MIN = 0.17
V_MAX = 0.22
W_MAX = 0.8      # turn-rate limit of velocity_smoother in nav2_exploration.yaml
V_DEAD = 0.02    # after the collision monitor
W_DEAD = 0.03


def floor(v, w):
    speed = abs(v)
    if speed < V_STOP:
        return 0.0, 0.0 if abs(w) < W_DEAD else w
    target = min(max(speed, V_MIN), V_MAX)
    k = target / speed
    limit = max(W_MAX, abs(w))
    return math.copysign(target, v), min(max(w * k, -limit), limit)


def deadband(v, w):
    return (0.0 if abs(v) < V_DEAD else v), (0.0 if abs(w) < W_DEAD else w)


def main():
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist

    rclpy.init()
    node = Node('cmd_shaper')

    def relay(src, dst, fn):
        pub = node.create_publisher(Twist, dst, 10)

        def cb(msg):
            msg.linear.x, msg.angular.z = fn(msg.linear.x, msg.angular.z)
            pub.publish(msg)

        node.create_subscription(Twist, src, cb, 10)

    relay('cmd_vel_smoothed', 'cmd_vel_shaped', floor)
    relay('cmd_vel_checked', 'cmd_vel', deadband)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
