"""可观测性启动：话题健康诊断 + 可选的 rqt 工具组。

诊断结果统一发到 /diagnostics（diagnostic_msgs/DiagnosticArray），任何
看得懂 diagnostic_msgs 的工具都能消费：rqt_runtime_monitor、ros2 doctor、
自建看板。

日志时间戳用 Jazzy 新增的 {date_time_with_ms} 占位符——Humble 时代只能打印
秒级 epoch，出问题对齐时间很痛苦。

Usage:
    ros2 launch robot_observability observability.launch.py
    ros2 launch robot_observability observability.launch.py profile:=sim rqt:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _diagnostics_node(context, *args, **kwargs):
	"""按 profile 选阈值文件。用 OpaqueFunction 在 launch 期解析，
	避免为两种 profile 各写一个互斥的 Node。"""
	pkg = get_package_share_directory('robot_observability')
	profile = LaunchConfiguration('profile').perform(context)
	period = LaunchConfiguration('period').perform(context)

	filename = 'observability_sim.yaml' if profile == 'sim' else 'observability.yaml'

	return [
		Node(
			package='robot_observability',
			executable='diagnostics_node',
			name='diagnostics_node',
			parameters=[
				os.path.join(pkg, 'config', filename),
				{'diagnostic_period': float(period)},
			],
			output='screen',
		)
	]


def generate_launch_description():
	rqt = LaunchConfiguration('rqt')
	log_timestamp = LaunchConfiguration('log_timestamp')

	# {date_time_with_ms} 是 Jazzy 才有的 token，Humble 上会原样打印
	console_format = SetEnvironmentVariable(
		'RCUTILS_CONSOLE_OUTPUT_FORMAT',
		'[{severity}] [{date_time_with_ms}] [{name}]: {message}',
		condition=IfCondition(log_timestamp),
	)

	# ---- rqt 工具组（只在 rqt:=true 时起）----
	rqt_nodes = [
		Node(package='rqt_console', executable='rqt_console',
		     name='rqt_console', output='screen', condition=IfCondition(rqt)),
		Node(package='rqt_runtime_monitor', executable='rqt_runtime_monitor',
		     name='rqt_runtime_monitor', output='screen', condition=IfCondition(rqt)),
		Node(package='rqt_graph', executable='rqt_graph',
		     name='rqt_graph', output='screen', condition=IfCondition(rqt)),
		Node(package='rqt_topic', executable='rqt_topic',
		     name='rqt_topic', output='screen', condition=IfCondition(rqt)),
	]

	return LaunchDescription([
		DeclareLaunchArgument(
			'profile', default_value='real',
			description='阈值配置: real (实车) 或 sim (仿真)'),
		DeclareLaunchArgument(
			'period', default_value='1.0',
			description='诊断发布周期（秒）'),
		DeclareLaunchArgument(
			'rqt', default_value='false',
			description='是否同时启动 rqt_console / runtime_monitor / graph / topic'),
		DeclareLaunchArgument(
			'log_timestamp', default_value='true',
			description='给控制台日志加上毫秒级可读时间戳'),
		console_format,
		OpaqueFunction(function=_diagnostics_node),
		*rqt_nodes,
	])
