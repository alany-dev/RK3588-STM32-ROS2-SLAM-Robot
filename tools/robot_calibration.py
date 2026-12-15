#!/usr/bin/env python3
"""Robot runtime calibration helper for the STM32 protocol v5 gateway.

Run on the robot (LubanCat) after sourcing ROS and the gateway workspace:

  source /opt/ros/jazzy/setup.bash
  source /home/cat/work/robot-can-gateway/install/setup.bash
  python3 tools/robot_calibration.py status

The script only talks to the gateway's ROS parameters and the
/calibration/command service; all validation, CAN sequencing, flash access and
safety interlocks live in the gateway/MCU.
"""
import argparse
import math
import sys
import time

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.parameter_client import AsyncParameterClient
    from rcl_interfaces.msg import ParameterType
    from robot_can_gateway.srv import CalibCommand
except ImportError as exc:
    sys.stderr.write(
        "无法导入 ROS 2 模块：%s\n"
        "请先 source /opt/ros/jazzy/setup.bash 和 "
        "source /home/cat/work/robot-can-gateway/install/setup.bash\n" % exc)
    raise SystemExit(2)

# (ROS parameter name, type, unit, description), in MCU parameter-ID order 1..23.
PARAMS = [
    ("tilt.center_us", "int", "us", "云台俯仰中位脉宽"),
    ("tilt.min_us", "int", "us", "云台俯仰最小脉宽"),
    ("tilt.max_us", "int", "us", "云台俯仰最大脉宽"),
    ("tilt.us_per_deg", "float", "us/deg", "云台俯仰每度脉宽（带符号）"),
    ("tilt.min_deg", "float", "deg", "云台俯仰负向角度上限"),
    ("tilt.max_deg", "float", "deg", "云台俯仰正向角度上限"),
    ("pan.center_us", "int", "us", "云台水平中位脉宽"),
    ("pan.min_us", "int", "us", "云台水平最小脉宽"),
    ("pan.max_us", "int", "us", "云台水平最大脉宽"),
    ("pan.us_per_deg", "float", "us/deg", "云台水平每度脉宽（带符号）"),
    ("pan.min_deg", "float", "deg", "云台水平负向角度上限"),
    ("pan.max_deg", "float", "deg", "云台水平正向角度上限"),
    ("steer.center_us", "int", "us", "前轮转向中位脉宽（直行）"),
    ("steer.min_us", "int", "us", "前轮转向最小脉宽"),
    ("steer.max_us", "int", "us", "前轮转向最大脉宽"),
    ("steer.us_per_deg", "float", "us/deg", "前轮转向每度脉宽（带符号）"),
    ("steer.min_deg", "float", "deg", "前轮转向负向角度上限"),
    ("steer.max_deg", "float", "deg", "前轮转向正向角度上限"),
    ("chassis.wheel_diameter_mm", "float", "mm", "驱动轮直径"),
    ("chassis.gear_ratio", "float", "-", "电机到车轮减速比"),
    ("chassis.encoder_lines", "int", "lines", "编码器每转线数"),
    ("chassis.wheelbase_mm", "float", "mm", "前后轴距"),
    ("chassis.track_width_mm", "float", "mm", "左右轮距"),
]
PARAM_MAP = {name: (kind, unit, desc) for name, kind, unit, desc in PARAMS}


class CalibrationCLI(Node):
    def __init__(self, gateway_node):
        super().__init__("robot_calibration_cli")
        self.gateway_node = gateway_node
        self.param_client = AsyncParameterClient(self, gateway_node)
        self.srv_client = self.create_client(CalibCommand, "/calibration/command")

    def _spin_future(self, future, timeout_sec):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout_sec)
        if not future.done():
            return None
        try:
            return future.result()
        except Exception as exc:  # noqa: BLE001
            raise RuntimeError("ROS 调用失败：%s" % exc) from exc

    def wait_ready(self, timeout_sec=8.0):
        if not self.param_client.wait_for_services(timeout_sec=timeout_sec):
            raise RuntimeError("等待参数服务超时（节点 %s 是否在运行？）" % self.gateway_node)
        if not self.srv_client.wait_for_service(timeout_sec=timeout_sec):
            raise RuntimeError("等待 /calibration/command 超时")

    def service(self, command, axis=0, value=0.0, timeout_sec=6.0):
        req = CalibCommand.Request()
        req.command = command
        req.axis = int(axis)
        req.value = float(value)
        future = self.srv_client.call_async(req)
        resp = self._spin_future(future, timeout_sec)
        if resp is None:
            raise RuntimeError("服务 /calibration/command 超时（command=%s）" % command)
        return bool(resp.ok), str(resp.message)

    def get_values(self, names):
        future = self.param_client.get_parameters(names)
        resp = self._spin_future(future, 5.0)
        if resp is None:
            raise RuntimeError("读取参数超时")
        out = {}
        for name, pv in zip(names, resp.values):
            kind = PARAM_MAP[name][0]
            if pv.type == ParameterType.PARAMETER_INTEGER:
                out[name] = int(pv.integer_value)
            elif pv.type == ParameterType.PARAMETER_DOUBLE:
                out[name] = float(pv.double_value)
            else:
                out[name] = None
        return out

    def set_value(self, name, value):
        kind = PARAM_MAP[name][0]
        if kind == "int":
            ivalue = int(round(value))
            if abs(value - ivalue) > 1e-6:
                raise RuntimeError("%s 需要整数，收到 %r" % (name, value))
            param = Parameter(name, Parameter.Type.INTEGER, ivalue)
        else:
            param = Parameter(name, Parameter.Type.DOUBLE, float(value))
        future = self.param_client.set_parameters([param])
        resp = self._spin_future(future, 5.0)
        if resp is None:
            raise RuntimeError("设置参数超时")
        result = resp.results[0]
        if not result.successful:
            raise RuntimeError("设置被拒绝：%s" % result.reason)
        # The gateway sends the SET to the MCU and rolls back on rejection or
        # timeout. Wait briefly and read back so the operator sees the truth.
        time.sleep(0.45)
        current = self.get_values([name])[name]
        expected = int(round(value)) if kind == "int" else float(value)
        if current is None or abs(float(current) - float(expected)) > 1e-6:
            raise RuntimeError("回读不一致：%s 期望 %r，实际 %r（MCU 可能拒绝或超时）" %
                               (name, expected, current))
        return current


def _print_table(values):
    print("%-30s %12s  %-8s %s" % ("参数", "值", "单位", "说明"))
    for name, _kind, unit, desc in PARAMS:
        value = values.get(name)
        if value is None:
            shown = "<未同步>"
        elif isinstance(value, float):
            shown = ("%.4f" % value).rstrip("0").rstrip(".")
        else:
            shown = str(value)
        print("%-30s %12s  %-8s %s" % (name, shown, unit, desc))


def _wait_synced(cli, timeout_sec=8.0):
    deadline = time.time() + timeout_sec
    while time.time() < deadline:
        ok, message = cli.service("status")
        if ok and "synced=true" in message:
            return True
        time.sleep(0.2)
    return False


def _require_session(cli):
    ok, message = cli.service("status")
    if not ok:
        raise RuntimeError("读取状态失败：%s" % message)
    if "session_active=true" not in message:
        raise RuntimeError("当前不在校准会话中，请先执行 enter（车轮会锁止、转向/云台回中）")


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="STM32 运行时标定工具（通过 /calibration/command 与 ROS 参数）")
    parser.add_argument("--node", default="/can_gateway",
                        help="网关节点名（默认 /can_gateway）")
    sub = parser.add_subparsers(dest="cmd", required=True)

    sub.add_parser("status", help="显示校准会话与同步状态")
    sub.add_parser("dump", help="读取全部 23 个标定参数")
    p_get = sub.add_parser("get", help="读取一个标定参数")
    p_get.add_argument("name", choices=[n for n, *_ in PARAMS])
    p_set = sub.add_parser("set", help="设置一个标定参数（需要空闲安全或校准会话）")
    p_set.add_argument("name", choices=[n for n, *_ in PARAMS])
    p_set.add_argument("value", type=float)
    sub.add_parser("enter", help="进入校准会话（锁轮、停止阿克曼、转向/云台回中）")
    sub.add_parser("exit", help="退出校准会话（回中、保持制动）")
    p_servo = sub.add_parser("servo", help="校准会话内输出原始舵机脉宽")
    p_servo.add_argument("axis", choices=["tilt", "pan", "steer"])
    p_servo.add_argument("pulse", type=float, help="脉宽 µs（500..2500）")
    p_steer = sub.add_parser("steer", help="校准会话内按角度测试前轮转向")
    p_steer.add_argument("deg", type=float, help="目标角度（度，按标定表限幅）")
    sub.add_parser("save", help="将当前 23 个参数保存到 MCU Flash Sector 7")
    p_def = sub.add_parser("defaults", help="恢复 MCU 默认值（不自动保存）")
    p_def.add_argument("--yes", action="store_true", help="确认恢复默认值")
    args = parser.parse_args(argv)

    rclpy.init()
    cli = CalibrationCLI(args.node)
    try:
        cli.wait_ready()
        if args.cmd == "status":
            ok, message = cli.service("status")
            print(("OK  " if ok else "ERR ") + message)
            return 0 if ok else 1
        if not _wait_synced(cli):
            print("警告：网关尚未完成与 MCU 的参数同步（继续执行，但读值可能还是本地默认值）",
                  file=sys.stderr)
        if args.cmd == "dump":
            values = cli.get_values([n for n, *_ in PARAMS])
            _print_table(values)
            return 0
        if args.cmd == "get":
            value = cli.get_values([args.name])[args.name]
            kind, unit, _ = PARAM_MAP[args.name]
            if value is None:
                print("%s = <未同步>" % args.name)
                return 1
            shown = str(int(value)) if kind == "int" else ("%.4f" % value).rstrip("0").rstrip(".")
            print("%s = %s %s" % (args.name, shown, unit))
            return 0
        if args.cmd == "set":
            value = cli.set_value(args.name, args.value)
            kind, unit, _ = PARAM_MAP[args.name]
            shown = str(int(value)) if kind == "int" else ("%.4f" % value).rstrip("0").rstrip(".")
            print("已设置并回读确认：%s = %s %s" % (args.name, shown, unit))
            return 0
        if args.cmd == "enter":
            ok, message = cli.service("enter")
            print(("OK  " if ok else "ERR ") + message)
            return 0 if ok else 1
        if args.cmd == "exit":
            ok, message = cli.service("exit")
            print(("OK  " if ok else "ERR ") + message)
            return 0 if ok else 1
        if args.cmd == "servo":
            _require_session(cli)
            axis = {"tilt": 1, "pan": 2, "steer": 3}[args.axis]
            ok, message = cli.service("servo_pulse", axis=axis, value=args.pulse)
            print(("OK  " if ok else "ERR ") + message)
            return 0 if ok else 1
        if args.cmd == "steer":
            _require_session(cli)
            ok, message = cli.service("steer_deg", value=args.deg)
            print(("OK  " if ok else "ERR ") + message)
            return 0 if ok else 1
        if args.cmd == "save":
            ok, message = cli.service("save", timeout_sec=6.0)
            print(("OK  " if ok else "ERR ") + message)
            return 0 if ok else 1
        if args.cmd == "defaults":
            if not args.yes:
                print("恢复默认值会覆盖当前 23 个参数（不自动保存）；确认请加 --yes",
                      file=sys.stderr)
                return 2
            ok, message = cli.service("defaults", timeout_sec=6.0)
            if ok and _wait_synced(cli, 5.0):
                message += " (resynced)"
            elif ok:
                print("警告：默认值已恢复，但等待网关重新同步超时", file=sys.stderr)
            print(("OK  " if ok else "ERR ") + message)
            return 0 if ok else 1
        return 2
    except RuntimeError as exc:
        print("错误：%s" % exc, file=sys.stderr)
        return 1
    finally:
        cli.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
