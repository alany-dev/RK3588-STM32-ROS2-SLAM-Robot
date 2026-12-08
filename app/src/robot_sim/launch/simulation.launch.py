"""Gazebo Harmonic 仿真启动 — 阿克曼底盘 + 2-DOF 云台 + 相机。

链路：
  gz sim (Harmonic)  ->  ros_gz_bridge  ->  ROS2 话题
  robot_state_publisher (URDF -> TF)
  slam_toolbox (可选, 默认开)

发布话题：
  /scan             sensor_msgs/LaserScan
  /imu              sensor_msgs/Imu          (底盘 IMU)
  /camera_imu       sensor_msgs/Imu          (相机 IMU, 防抖用)
  /odom             nav_msgs/Odometry
  /camera/image_raw sensor_msgs/Image
  /camera/camera_info sensor_msgs/CameraInfo
  /clock            rosgraph_msgs/Clock

订阅话题：
  /cmd_vel            geometry_msgs/Twist     (阿克曼: linear.x + angular.z)
  /gimbal/yaw_cmd     std_msgs/Float64        (云台偏航角 rad)
  /gimbal/pitch_cmd   std_msgs/Float64        (云台俯仰角 rad)

Usage:
    ros2 launch robot_sim simulation.launch.py
    ros2 launch robot_sim simulation.launch.py gui:=false        # 无界面
    ros2 launch robot_sim simulation.launch.py rviz:=true        # 附带 RViz 可视化
    ros2 launch robot_sim simulation.launch.py use_gimbal:=false # 不要云台
    ros2 launch robot_sim simulation.launch.py slam:=false       # 不启动 SLAM
    ros2 launch robot_sim simulation.launch.py observe:=true     # 开诊断 (含 RTF)
    ros2 launch robot_sim simulation.launch.py record:=true      # 录一份 MCAP bag
"""

import os
import subprocess
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
	DeclareLaunchArgument,
	IncludeLaunchDescription,
	OpaqueFunction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.logging import get_logger
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _spawn_when_gazebo_ready(context, spawn):
	"""轮询 Gazebo create 服务，替代不保证服务已就绪的固定 3 秒延时。"""
	world_path = LaunchConfiguration('world').perform(context)
	world_name = ET.parse(world_path).getroot().find('world').get('name')
	service = '/world/{}/create'.format(world_name)
	timeout = float(LaunchConfiguration('spawn_service_timeout').perform(context))
	deadline = time.monotonic() + timeout
	logger = get_logger('robot_sim.spawn')
	while time.monotonic() < deadline:
		try:
			result = subprocess.run(
				['gz', 'service', '-l'], capture_output=True, text=True, timeout=2.0,
				check=False)
			if result.returncode == 0 and service in result.stdout.splitlines():
				return [spawn]
		except (OSError, subprocess.TimeoutExpired):
			pass
		time.sleep(0.2)
	raise RuntimeError('等待 Gazebo 服务 {} 超过 {:.1f}s'.format(service, timeout))


def _observability(context, *args, **kwargs):
	"""仿真默认不带诊断；observe:=true 时用 sim 阈值（实时因子低，
	实车阈值会满屏告警）。包缺失就静默跳过。"""
	observe = LaunchConfiguration('observe').perform(context).lower() in ('1', 'true', 'yes')
	record = LaunchConfiguration('record').perform(context).lower() in ('1', 'true', 'yes')
	if not (observe or record):
		return []

	try:
		pkg_obs = get_package_share_directory('robot_observability')
	except Exception:
		return []

	actions = []
	if observe:
		actions.append(IncludeLaunchDescription(
			PythonLaunchDescriptionSource(
				os.path.join(pkg_obs, 'launch', 'observability.launch.py')),
			launch_arguments={'profile': 'sim'}.items(),
		))
	if record:
		actions.append(IncludeLaunchDescription(
			PythonLaunchDescriptionSource(
				os.path.join(pkg_obs, 'launch', 'record.launch.py')),
			launch_arguments={
				'group': LaunchConfiguration('group'),
				'preset': LaunchConfiguration('preset'),
			}.items(),
		))
	return actions


def generate_launch_description():
	pkg_dir = get_package_share_directory('robot_sim')
	xacro_file = os.path.join(pkg_dir, 'urdf', 'robot_sim.xacro')
	bridge_config = os.path.join(pkg_dir, 'config', 'gz_bridge.yaml')

	use_gimbal = LaunchConfiguration('use_gimbal')
	gui = LaunchConfiguration('gui')
	slam_enabled = LaunchConfiguration('slam')
	world = LaunchConfiguration('world')
	rviz_enabled = LaunchConfiguration('rviz')

	# gui=false -> 只跑服务端（无渲染，适合 CI / SSH）

	# robot_description：xacro 展开（use_gimbal 透传，保证 URDF 与插件一致）
	robot_description = ParameterValue(
		Command(['xacro ', xacro_file, ' use_gimbal:=', use_gimbal]),
		value_type=str,
	)

	# ── Gazebo Harmonic ────────────────────────────────────────
	# gui=true  : -r 立即运行，带图形
	# gui=false : -s 只起服务端（无渲染，适合远程/CI）
	def _gz(gz_arg_str, cond):
		return IncludeLaunchDescription(
			PythonLaunchDescriptionSource(
				os.path.join(
					get_package_share_directory('ros_gz_sim'),
					'launch', 'gz_sim.launch.py')
			),
			launch_arguments={
				'gz_args': [gz_arg_str, world],
			}.items(),
			condition=cond,
		)

	gz_sim_gui = _gz('-r -v 3 ', IfCondition(gui))
	gz_sim_headless = _gz('-r -s -v 3 ', UnlessCondition(gui))

	# ── robot_state_publisher ──────────────────────────────────
	state_pub = Node(
		package='robot_state_publisher',
		executable='robot_state_publisher',
		parameters=[{
			'robot_description': robot_description,
			'use_sim_time': True,
		}],
		output='screen',
	)

	# ── 把模型 spawn 进 Gazebo ─────────────────────────────────
	spawn = Node(
		package='ros_gz_sim',
		executable='create',
		arguments=['-topic', 'robot_description', '-name', 'tars_robot',
			'-z', '0.05'],
		output='screen',
	)

	# ── gz <-> ROS2 桥接 ───────────────────────────────────────
	bridge = Node(
		package='ros_gz_bridge',
		executable='parameter_bridge',
		parameters=[{
			'config_file': bridge_config,
			'use_sim_time': True,
		}],
		output='screen',
	)

	# ── 里程计整理（修正 frame_id + 发 odom->base_footprint TF）──
	# gz 的 AckermannSteering 只发 Odometry 消息、不发 TF，且 frame_id 带模型名
	# 前缀（tars_robot/odom），直接给 SLAM/Nav2 用会断 TF 树。
	odom_tf = Node(
		package='robot_sim',
		executable='odom_tf_node',
		name='odom_tf',
		parameters=[{
			'odom_frame': 'odom',
			'base_frame': 'base_footprint',
			'publish_tf': True,
			'input_topic': '/odom_gz',
			'output_topic': '/odom',
			'use_sim_time': True,
		}],
		output='screen',
	)

	# ── 云台指令节点（限幅 + 平滑）──────────────────────────────
	gimbal_cmd = Node(
		package='robot_sim',
		executable='gimbal_cmd_node',
		name='gimbal_cmd',
		parameters=[{
			'rate_limit': 1.5,
			'publish_rate': 50.0,
			'use_sim_time': True,
		}],
		output='screen',
		condition=IfCondition(use_gimbal),
	)

	# ── SLAM Toolbox（可选）─────────────────────────────────────
	slam = IncludeLaunchDescription(
		PythonLaunchDescriptionSource(
			os.path.join(
				get_package_share_directory('slam_toolbox'),
				'launch', 'online_async_launch.py')
		),
		launch_arguments={
			'slam_params_file': os.path.join(
				pkg_dir, 'config', 'mapper_params_sim.yaml'),
			'use_sim_time': 'true',
		}.items(),
		condition=IfCondition(slam_enabled),
	)

	# ── RViz2（可选）───────────────────────────────────────────
	# 默认关闭：无 X11 的机器（CI / 纯 SSH）会因找不到 DISPLAY 而刷屏报错。
	# 需要看图时加 rviz:=true，并保证 DISPLAY 可用。
	rviz = Node(
		package='rviz2',
		executable='rviz2',
		name='rviz2',
		arguments=['-d', os.path.join(pkg_dir, 'config', 'robot_sim.rviz')],
		parameters=[{'use_sim_time': True}],
		output='screen',
		condition=IfCondition(rviz_enabled),
	)

	return LaunchDescription([
		DeclareLaunchArgument(
			'use_gimbal', default_value='true',
			description='是否包含 2-DOF 云台与相机'),
		DeclareLaunchArgument(
			'gui', default_value='true',
			description='是否打开 Gazebo 图形界面'),
		DeclareLaunchArgument(
			'rviz', default_value='false',
			description='是否同时启动 RViz2（需要 DISPLAY）'),
		DeclareLaunchArgument(
			'slam', default_value='true',
			description='是否启动 slam_toolbox（用 Nav2 时置 false）'),
		DeclareLaunchArgument(
			'world',
			default_value=os.path.join(pkg_dir, 'worlds', 'room.world'),
			description='Gazebo 世界文件路径'),
		DeclareLaunchArgument(
			'observe', default_value='false',
			description='启动诊断节点 (/diagnostics，含仿真 RTF 监控)'),
		DeclareLaunchArgument(
			'record', default_value='false',
			description='启动 rosbag 录制 (MCAP + zstd)'),
		DeclareLaunchArgument(
			'group', default_value='debug',
			description='录制分组: all / sensors / nav / debug'),
		DeclareLaunchArgument(
			'preset', default_value='zstd_fast',
			description='MCAP 压缩预设: none / fastwrite / zstd_fast / zstd_small'),
		DeclareLaunchArgument(
			'spawn_service_timeout', default_value='30.0',
			description='等待 Gazebo /world/<name>/create 服务的秒数'),
		gz_sim_gui,
		gz_sim_headless,
		state_pub,
		# spawn 由 Gazebo create 服务就绪事件驱动；其余 ROS 订阅者无需固定延时。
		OpaqueFunction(function=_spawn_when_gazebo_ready, args=[spawn]),
		bridge,
		odom_tf,
		gimbal_cmd,
		slam,
		rviz,
		OpaqueFunction(function=_observability),
	])
