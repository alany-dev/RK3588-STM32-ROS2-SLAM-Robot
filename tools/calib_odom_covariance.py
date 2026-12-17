#!/usr/bin/env python3
"""Estimate an odometry twist variance from a finite, passive sample window.

This tool only subscribes to odometry. It never publishes motion commands.
"""
import argparse
import math
import sys
import time

try:
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
except ImportError as exc:
    sys.stderr.write(
        "无法导入 ROS 2 模块：%s\n请先 source ROS 2 和工作区环境。\n" % exc)
    raise SystemExit(2)


class VarianceSampler(Node):
    def __init__(self, topic, field, target_samples):
        super().__init__("robot_odom_covariance_sampler")
        self.field = field
        self.target_samples = target_samples
        self.count = 0
        self.mean = 0.0
        self.m2 = 0.0
        self.subscription = self.create_subscription(
            Odometry, topic, self.on_odom, qos_profile_sensor_data)

    def on_odom(self, message):
        twist = message.twist.twist
        value = (twist.linear.x if self.field == "linear"
                 else twist.angular.z)
        if not math.isfinite(value):
            return
        self.count += 1
        delta = value - self.mean
        self.mean += delta / self.count
        self.m2 += delta * (value - self.mean)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Passively estimate linear.x or angular.z odometry variance")
    parser.add_argument("--field", choices=("linear", "angular"), required=True)
    parser.add_argument("--samples", type=int, default=100)
    parser.add_argument("--topic", default="/odom")
    parser.add_argument("--timeout", type=float, default=15.0)
    args = parser.parse_args(argv)
    if not 1 <= args.samples <= 10000:
        parser.error("--samples must be between 1 and 10000")
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout must be a finite positive number")

    rclpy.init()
    node = VarianceSampler(args.topic, args.field, args.samples)
    deadline = time.monotonic() + args.timeout
    try:
        while rclpy.ok() and node.count < args.samples and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.count < args.samples:
            print("只收到 %d/%d 个有效样本；未生成方差结果。" %
                  (node.count, args.samples), file=sys.stderr)
            return 1
        variance = node.m2 / node.count
        index = 0 if args.field == "linear" else 35
        unit = "m/s" if args.field == "linear" else "rad/s"
        print("topic=%s field=twist.twist.%s samples=%d" %
              (args.topic, "linear.x" if args.field == "linear" else "angular.z", node.count))
        print("mean=%.9g %s population_variance=%.9g %s^2" %
              (node.mean, unit, variance, unit))
        print("estimated_twist.covariance[%d]=%.9g" % (index, variance))
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
