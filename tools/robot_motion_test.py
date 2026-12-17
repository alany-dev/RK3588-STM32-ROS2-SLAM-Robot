#!/usr/bin/env python3
"""Short, supervised best-effort Ackermann motion test through the ROS gateway.

The gateway enforces the speed, curvature, lease and heartbeat limits. This
client additionally requires a live joystick deadman and fresh /odom_raw data.
Neither layer is a hard safety cutoff; keep the chassis secured and the physical
E-stop within reach.
"""
import argparse
import math
import sys
import time

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Joy
    from robot_can_gateway.srv import MotionTestLease
except ImportError as exc:
    sys.stderr.write(
        "无法导入 ROS 2 模块：%s\n"
        "请先 source /opt/ros/jazzy/setup.bash 和网关工作区 setup.bash。\n" % exc)
    raise SystemExit(2)

SERVICE = "/motion_test/lease"
ODOM_TIMEOUT_SEC = 0.25
ODOM_SPEED_LIMIT_M_S = 0.08
ODOM_YAW_RATE_LIMIT_RAD_S = 0.25
COMMAND_PERIOD_SEC = 0.05
SERVICE_TIMEOUT_SEC = 0.10


class MotionTestClient(Node):
    def __init__(self, deadman_topic, button_index, odom_topic):
        super().__init__("robot_motion_test_cli")
        self.client = self.create_client(MotionTestLease, SERVICE)
        self.deadman_button_index = button_index
        self.deadman_pressed = False
        self.deadman_received_at = 0.0
        self.odom = None
        self.odom_received_at = 0.0
        self.create_subscription(Joy, deadman_topic, self.on_joy, qos_profile_sensor_data)
        self.create_subscription(Odometry, odom_topic, self.on_odom, qos_profile_sensor_data)

    def on_joy(self, message):
        self.deadman_received_at = time.monotonic()
        self.deadman_pressed = (
            0 <= self.deadman_button_index < len(message.buttons) and
            message.buttons[self.deadman_button_index] == 1)

    def on_odom(self, message):
        self.odom = message
        self.odom_received_at = time.monotonic()

    def call(self, action, token=0, vx=0.0, wz=0.0, duration=0.0, timeout=0.20):
        request = MotionTestLease.Request()
        request.action = action
        request.token = token
        request.vx = vx
        request.wz = wz
        request.requested_duration_sec = duration
        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError("/motion_test/lease service timed out during %s" % action)
        response = future.result()
        if response is None or not response.ok:
            message = response.message if response is not None else "no service response"
            raise RuntimeError(message)
        return response

    def wait_for_odom(self, timeout_sec=2.0):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.odom is not None and time.monotonic() - self.odom_received_at <= ODOM_TIMEOUT_SEC:
                return
        raise RuntimeError("fresh /odom_raw is unavailable; no motion lease acquired")

    def odom_is_safe(self):
        if self.odom is None or time.monotonic() - self.odom_received_at > ODOM_TIMEOUT_SEC:
            return False, "raw odometry is missing or stale"
        twist = self.odom.twist.twist
        if (not math.isfinite(twist.linear.x) or not math.isfinite(twist.angular.z) or
                abs(twist.linear.x) > ODOM_SPEED_LIMIT_M_S or
                abs(twist.angular.z) > ODOM_YAW_RATE_LIMIT_RAD_S):
            return False, "raw odometry exceeded the software stop threshold"
        return True, ""


def confirm_operator():
    print("仅限封闭场地、车轮架空/可控，并由操作者全程监督。实体急停必须在手边。")
    print("本工具的 ROS 定时/进程内限时不是硬件安全截止；其他发布者、进程卡顿或 CAN 故障仍可能破坏停止保证。")
    return input("确认场地与实体急停后输入 RUN：").strip() == "RUN"


def main(argv=None):
    parser = argparse.ArgumentParser(description="通过网关执行低速、限时 Ackermann 测试")
    subparsers = parser.add_subparsers(dest="action", required=True)
    hold = subparsers.add_parser("hold", help="操作者持续按住手柄 deadman 时运行一个短脉冲")
    hold.add_argument("--vx", type=float, required=True, help="前进速度 m/s，网关上限 0.05")
    hold.add_argument("--wz", type=float, required=True, help="角速度 rad/s，必须满足 Ackermann 曲率限制")
    hold.add_argument("--seconds", type=float, default=1.0, help="脉冲时长，最大 2 秒")
    hold.add_argument("--deadman-topic", default="/joy")
    hold.add_argument("--button-index", type=int, required=True, help="Joy.buttons 中按住时为 1 的按钮索引")
    hold.add_argument("--odom-topic", default="/odom_raw")
    subparsers.add_parser("reset", help="人工检查后重置网关锁定；服务还会核对静止与无发布者")
    args = parser.parse_args(argv)

    if args.action == "hold":
        if not math.isfinite(args.seconds) or not 0.1 <= args.seconds <= 2.0:
            parser.error("--seconds must be between 0.1 and 2.0")
        if not math.isfinite(args.vx) or not math.isfinite(args.wz):
            parser.error("--vx and --wz must be finite")
        if abs(args.vx) > 0.05:
            parser.error("--vx exceeds the gateway limit of 0.05 m/s")
        if args.button_index < 0:
            parser.error("--button-index must be non-negative")
        if not confirm_operator():
            print("已取消；没有申请运动租约。")
            return 2
    else:
        print("只在机器人静止、实体急停可触及且所有 /cmd_vel 发布者均已停止后重置锁定。")
        if input("检查现场后输入 RESET：").strip() != "RESET":
            print("已取消。")
            return 2

    rclpy.init()
    node = MotionTestClient(
        getattr(args, "deadman_topic", "/joy"),
        getattr(args, "button_index", 0),
        getattr(args, "odom_topic", "/odom_raw"))
    token = 0
    try:
        if not node.client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("等待 %s 超时" % SERVICE)
        if args.action == "reset":
            response = node.call("reset", timeout=1.0)
            print("OK: " + response.message)
            return 0

        node.wait_for_odom()
        response = node.call("acquire", vx=0.0, wz=0.0, duration=args.seconds)
        token = response.token
        print("租约已获准；按住指定 deadman 才会发送非零目标。松开即发送零速。")
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.0)
            safe, reason = node.odom_is_safe()
            if not safe:
                raise RuntimeError(reason)
            deadman_fresh = time.monotonic() - node.deadman_received_at <= 0.2
            active = deadman_fresh and node.deadman_pressed
            vx, wz = (args.vx, args.wz) if active else (0.0, 0.0)
            node.call("command", token=token, vx=vx, wz=wz,
                      timeout=SERVICE_TIMEOUT_SEC)
            time.sleep(COMMAND_PERIOD_SEC)
        print("时长到达；释放租约并进入网关锁定状态。")
        return 0
    except KeyboardInterrupt:
        print("\n收到中断；尝试释放租约并发送停止目标。", file=sys.stderr)
        return 130
    except RuntimeError as exc:
        print("错误：%s" % exc, file=sys.stderr)
        return 1
    finally:
        try:
            if token:
                try:
                    node.call("command", token=token, vx=0.0, wz=0.0, timeout=0.20)
                except Exception as exc:
                    print("停止目标未获网关确认；请立即使用实体急停：%s" % exc,
                          file=sys.stderr)
                try:
                    node.call("release", token=token, timeout=0.20)
                    print("Motion-test lease released; gateway remains locked until explicit reset.")
                except Exception as exc:
                    print("释放租约失败（请立即使用实体急停并检查状态）：%s" % exc,
                          file=sys.stderr)
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
