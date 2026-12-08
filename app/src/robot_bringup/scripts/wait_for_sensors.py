#!/usr/bin/env python3
"""Wait for the minimum sensor set required by the full demo."""

import argparse
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan


class SensorReadiness(Node):
    def __init__(self, timeout):
        super().__init__('sensor_readiness')
        self._deadline = time.monotonic() + timeout
        self._received = set()
        self.create_subscription(
            Odometry, '/odom', self._make_callback('odom'), qos_profile_sensor_data)
        self.create_subscription(
            LaserScan, '/scan', self._make_callback('scan'), qos_profile_sensor_data)
        self.create_subscription(
            Image, '/camera/image_raw', self._make_callback('camera'),
            qos_profile_sensor_data)

    def _make_callback(self, name):
        def callback(msg):
            stamp = msg.header.stamp
            stamp_sec = stamp.sec + stamp.nanosec * 1e-9
            now_sec = self.get_clock().now().nanoseconds * 1e-9
            age_sec = now_sec - stamp_sec
            if stamp_sec <= 0.0 or age_sec < -0.1 or age_sec > 1.5:
                self.get_logger().warning(
                    f'not ready: {name} timestamp invalid or stale (age={age_sec:.3f}s)')
                return
            if name not in self._received:
                self._received.add(name)
                self.get_logger().info(f'ready: received fresh {name}')
        return callback

    def wait(self):
        required = {'odom', 'scan', 'camera'}
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if required.issubset(self._received):
                return True
            if time.monotonic() >= self._deadline:
                missing = ', '.join(sorted(required - self._received))
                self.get_logger().fatal(f'sensor readiness timeout; missing: {missing}')
                return False
        return False


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--timeout', type=float, default=30.0)
    args = parser.parse_args()
    if args.timeout <= 0.0:
        parser.error('--timeout must be positive')
    rclpy.init()
    node = None
    try:
        node = SensorReadiness(args.timeout)
        ready = node.wait()
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if ready else 1


if __name__ == '__main__':
    sys.exit(main())
