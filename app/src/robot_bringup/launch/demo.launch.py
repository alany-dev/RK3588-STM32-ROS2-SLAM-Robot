"""Interview demo — 一键启动全栈自主导航.

Algorithm stack (one launch, full autonomous pipeline):
  - robot_can_gateway (自研):      CAN↔ROS2 SPSC Ring Buffer (阿克曼)
  - robot_state_publisher (开源):  URDF → static TF
  - ekf_node (开源):              EKF 2D sensor fusion
  - robot_ydlidar (适配):        /scan
  - robot_camera (自研 V4L2):    /camera/image_raw (UVC / MIPI 通用)
  - 云台 (2-DOF):                 /gimbal/yaw_angle + /gimbal/pitch_angle
  - nav2_bringup (开源):
      amcl (粒子滤波) + Navfn (Dijkstra) + DWB (动态窗口) + BT.CPP (行为树)
  - object_detector_node (自研):
      YOLOv8n FP16 NPU 推理 → /detections + /detection_image
  - robot_observability (自研):   /diagnostics 健康汇总 + 可选 bag 录制

  Timing: base(t=0) → sensors(t=3s: lidar+RGB) → nav(t=8s) → ai(t=12s: 等RGB就绪)

Usage:
    ros2 launch robot_bringup demo.launch.py
    ros2 launch robot_bringup demo.launch.py observe:=true      # 开诊断
    ros2 launch robot_bringup demo.launch.py record:=true       # 顺手录一份 bag
    ros2 launch robot_bringup demo.launch.py observe:=true record:=true group:=debug
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _observability(context, *args, **kwargs):
	"""可观测性接入是可选的：包没装或开关没开就什么也不做，
	不能因为诊断缺失就让整条 demo 起不来。"""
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
			launch_arguments={'profile': 'real'}.items(),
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
	pkg_bringup = get_package_share_directory('robot_bringup')
	pkg_ai = get_package_share_directory('robot_ai')

	base = IncludeLaunchDescription(
		PythonLaunchDescriptionSource(
			os.path.join(pkg_bringup, 'launch', 'base.launch.py')
		)
	)

	sensors = IncludeLaunchDescription(
		PythonLaunchDescriptionSource(
			os.path.join(pkg_bringup, 'launch', 'sensors.launch.py')
		)
	)

	nav = IncludeLaunchDescription(
		PythonLaunchDescriptionSource(
			os.path.join(pkg_bringup, 'launch', 'navigation.launch.py')
		)
	)

	ai = IncludeLaunchDescription(
		PythonLaunchDescriptionSource(
			os.path.join(pkg_ai, 'launch', 'ai.launch.py')
		)
	)

	return LaunchDescription([
		DeclareLaunchArgument(
			'observe', default_value='false',
			description='启动 robot_observability 诊断节点 (/diagnostics)'),
		DeclareLaunchArgument(
			'record', default_value='false',
			description='启动 rosbag 录制 (MCAP + zstd)'),
		DeclareLaunchArgument(
			'group', default_value='all',
			description='录制分组: all / sensors / nav / debug'),
		DeclareLaunchArgument(
			'preset', default_value='zstd_fast',
			description='MCAP 压缩预设: none / fastwrite / zstd_fast / zstd_small'),
		base,
		# 诊断在 t=0 就起：启动阶段的瞬时抖动才是最难复现的
		OpaqueFunction(function=_observability),
		TimerAction(period=3.0, actions=[sensors]),
		TimerAction(period=8.0, actions=[nav]),
		TimerAction(period=12.0, actions=[ai]),
	])
