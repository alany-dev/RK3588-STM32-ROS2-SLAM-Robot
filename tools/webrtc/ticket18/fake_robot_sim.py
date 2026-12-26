#!/usr/bin/env python3
# Minimal differential-drive robot for the ticket 18 real Nav2 run: consumes
# /cmd_vel from Nav2's controller/behavior servers and publishes /odom plus the
# odom->base_link TF.  A static map->odom transform carries the non-identity
# conversion used by the console's local-costmap click test.
import math
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


class FakeRobot(Node):
    def __init__(self):
        super().__init__('t18_fake_robot')
        self.declare_parameter('map_to_odom_x', 0.5)
        self.declare_parameter('map_to_odom_y', -0.3)
        self.declare_parameter('map_to_odom_yaw', 0.2)
        self.declare_parameter('cmd_vel_topic', 'cmd_vel')
        self.cmd_topic = self.get_parameter('cmd_vel_topic').value
        self.v = 0.0
        self.w = 0.0
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_cmd = 0.0
        self.last_tick = time.monotonic()
        self.static_tf = StaticTransformBroadcaster(self)
        self.tf = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.create_subscription(Twist, self.cmd_topic, self.on_cmd, 10)
        self.create_timer(0.02, self.tick)
        self.publish_static_map_to_odom()
        self.get_logger().info(
            f'fake robot ready: cmd_vel={self.cmd_topic}, map->odom='
            f"({self.get_parameter('map_to_odom_x').value}, "
            f"{self.get_parameter('map_to_odom_y').value}, "
            f"{self.get_parameter('map_to_odom_yaw').value})")

    def publish_static_map_to_odom(self):
        yaw = float(self.get_parameter('map_to_odom_yaw').value)
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = 'map'
        tf.child_frame_id = 'odom'
        tf.transform.translation.x = float(self.get_parameter('map_to_odom_x').value)
        tf.transform.translation.y = float(self.get_parameter('map_to_odom_y').value)
        tf.transform.rotation.z = math.sin(yaw / 2.0)
        tf.transform.rotation.w = math.cos(yaw / 2.0)
        self.static_tf.sendTransform(tf)

    def on_cmd(self, msg):
        self.v = float(msg.linear.x)
        self.w = float(msg.angular.z)
        self.last_cmd = time.monotonic()

    def tick(self):
        now = time.monotonic()
        dt = max(0.0, min(0.1, now - self.last_tick))
        self.last_tick = now
        if now - self.last_cmd > 0.5:
            self.v = 0.0
            self.w = 0.0
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.yaw += self.w * dt
        stamp = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        odom.twist.twist.linear.x = self.v
        odom.twist.twist.angular.z = self.w
        self.odom_pub.publish(odom)
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'base_link'
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation.z = math.sin(self.yaw / 2.0)
        tf.transform.rotation.w = math.cos(self.yaw / 2.0)
        self.tf.sendTransform(tf)


def main():
    rclpy.init()
    node = FakeRobot()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
