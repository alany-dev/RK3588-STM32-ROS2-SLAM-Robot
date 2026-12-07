"""LTTng 追踪启动（ros2_tracing），带优雅降级。

Jazzy 的 ros2_tracing 生态分三块：
  - tracetools        : 编译期插桩（rclcpp 等库内部的 tracepoint）
  - tracetools_launch : 这个 launch action，负责起 LTTng session
  - tracetools_read   : 把 CTF 结果读成 Python 对象（tracetools_analysis 用）

镜像里默认只装了 `tracetools`，缺 `tracetools_launch`/`ros2trace`。
所以这里不硬依赖：启动时 try import，缺了就打一条带安装命令的日志然后
继续（其余节点照常起来），而不是让整个 launch 失败。

装齐依赖（容器内）：
    apt install ros-jazzy-ros2trace ros-jazzy-tracetools-launch \\
                ros-jazzy-tracetools-read ros-jazzy-tracetools-analysis \\
                lttng-tools lttng-modules-dkms

采集后：
    babeltrace2 ~/.ros/tracing/<session>        # 人读
    ros2 trace --help                           # 或用 CLI 直接起 session

注意：LTTng 内核事件需要 lttng-modules，且用户需在 tracing 组或有 root，
否则只有 UST 事件可用（对分析 ROS2 发布/订阅链路通常够了）。

Usage:
    ros2 launch robot_observability trace.launch.py
    ros2 launch robot_observability trace.launch.py session:=nav_debug kernel:=true
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration

# UST（用户态）事件：覆盖 ROS2 图构建与消息流转的关键节点。
# 这些都来自 rcl/rclcpp 的编译期插桩，不需要额外配置。
DEFAULT_EVENTS_UST = [
	'ros2:rcl_init',
	'ros2:rcl_node_init',
	'ros2:rcl_publisher_init',
	'ros2:rcl_subscription_init',
	'ros2:rclcpp_subscription_init',
	'ros2:rclcpp_subscription_callback_added',
	'ros2:rclcpp_timer_link_node',
	'ros2:rclcpp_timer_callback_added',
	'ros2:rclcpp_callback_register',
	'ros2:rclcpp_executor_execute',
	'ros2:rclcpp_publish',
	'ros2:rclcpp_ipc_publish',
	'ros2:rclcpp_subscribe',
	'ros2:rmw_publish',
	'ros2:rmw_take',
]

# 内核事件：调度与中断，用来判断"消息延迟到底是软件还是被抢占"
DEFAULT_EVENTS_KERNEL = [
	'sched_switch',
	'sched_wakeup',
	'irq_handler_entry',
	'irq_handler_exit',
]


def _trace(context, *args, **kwargs):
	"""tracetools_launch 存在才真正启动 session，否则打印安装指引。"""
	session = LaunchConfiguration('session').perform(context)
	base_path = LaunchConfiguration('base_path').perform(context)
	append_timestamp = LaunchConfiguration('append_timestamp').perform(context).lower() in (
		'1', 'true', 'yes')
	want_kernel = LaunchConfiguration('kernel').perform(context).lower() in (
		'1', 'true', 'yes')

	try:
		from tracetools_launch.action import Trace
	except ImportError:
		return [
			LogInfo(msg='[trace] tracetools_launch 未安装，跳过追踪采集。'),
			LogInfo(msg='[trace] 安装: apt install ros-jazzy-ros2trace '
			            'ros-jazzy-tracetools-launch ros-jazzy-tracetools-read '
			            'lttng-tools'),
			LogInfo(msg='[trace] 其余节点不受影响，继续启动。'),
		]

	events_kernel = DEFAULT_EVENTS_KERNEL if want_kernel else []

	# 参数名在不同发行版略有差异，用 dict 构造再过滤，避免 TypeError
	options = {
		'session_name': session,
		'base_path': os.path.expanduser(base_path),
		'events_ust': DEFAULT_EVENTS_UST,
		'events_kernel': events_kernel,
	}
	try:
		action = Trace(append_timestamp=append_timestamp, **options)
	except TypeError:
		# 老版本没有 append_timestamp
		action = Trace(**options)

	return [
		LogInfo(msg=f'[trace] 开始采集 session={session} base_path={base_path} '
		            f'kernel_events={bool(events_kernel)}'),
		LogInfo(msg='[trace] 结束后用 babeltrace2 或 tracetools_analysis 读取 '
		            f'{base_path}/{session}'),
		action,
	]


def generate_launch_description():
	return LaunchDescription([
		DeclareLaunchArgument(
			'session', default_value='robot_trace',
			description='LTTng session 名，同时作为输出目录名'),
		DeclareLaunchArgument(
			'base_path', default_value='~/.ros/tracing',
			description='CTF 输出根目录'),
		DeclareLaunchArgument(
			'append_timestamp', default_value='true',
			description='session 名后追加时间戳，避免覆盖上次结果'),
		DeclareLaunchArgument(
			'kernel', default_value='false',
			description='是否同时采集内核事件（需 lttng-modules 与相应权限）'),
		OpaqueFunction(function=_trace),
	])
