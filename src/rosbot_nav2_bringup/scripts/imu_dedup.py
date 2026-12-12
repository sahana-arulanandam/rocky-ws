#!/usr/bin/env python3
"""Forward each WitMotion IMU sample exactly once, with strictly increasing header stamps.

Why: witmotion_node publishes from a wall timer at update_rate (50 Hz) and re-sends the
last complete sample each tick. The sensor produces ~10 Hz, so every sample arrives five
times with an identical header.stamp and identical data. Fusing the repeats would count
each measurement five times in robot_localization.

Frames are not changed here: the driver already labels the data 'imu_link' (raw sensor axes).
Topic names can be overridden with -p input_topic:=... -p output_topic:=...
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class ImuDedup(Node):
    def __init__(self):
        super().__init__('imu_dedup')
        self.declare_parameter('input_topic', '/witmotion/imu')
        self.declare_parameter('output_topic', '/witmotion/imu_dedup')
        self.declare_parameter('report_period_s', 10.0)

        self._last_stamp_ns = None
        self._n_in = 0
        self._n_out = 0
        self._pub = self.create_publisher(
            Imu, self.get_parameter('output_topic').value, qos_profile_sensor_data)
        self.create_subscription(
            Imu, self.get_parameter('input_topic').value, self._on_imu, qos_profile_sensor_data)
        self.create_timer(float(self.get_parameter('report_period_s').value), self._report)
        self.get_logger().info(
            'imu_dedup: %s -> %s' % (self.get_parameter('input_topic').value,
                                     self.get_parameter('output_topic').value))

    def _on_imu(self, msg):
        self._n_in += 1
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if self._last_stamp_ns is not None and stamp_ns <= self._last_stamp_ns:
            return  # repeat of the last sample (or out of order): drop
        self._last_stamp_ns = stamp_ns
        self._n_out += 1
        self._pub.publish(msg)

    def _report(self):
        self.get_logger().info('imu_dedup: received %d, forwarded %d unique samples' % (self._n_in, self._n_out))
        self._n_in = 0
        self._n_out = 0


def main():
    rclpy.init()
    node = ImuDedup()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
