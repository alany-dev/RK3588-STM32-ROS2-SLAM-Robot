"""Sensor bringup — YDLIDAR + 通用彩色相机.

Algorithm stack:
  - robot_ydlidar       (适配): YDLIDAR X2/X2L, /scan
  - robot_camera        (自研): 彩色图像 (/camera/image_raw)

雷达型号通过 params_file 切换（params/ 下按型号选），默认 X2。
相机部分与硬件型号无关：USB 免驱 (UVC) 或 MIPI CSI 摄像头都可以，
设备节点和像素格式留空时由节点自动探测。

Usage:
    ros2 launch robot_bringup sensors.launch.py
    ros2 launch robot_bringup sensors.launch.py lidar_params:=X4.yaml
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
	pkg_camera = get_package_share_directory('robot_camera')
	pkg_lidar = get_package_share_directory('robot_ydlidar')

	lidar_params = LaunchConfiguration('lidar_params')
	lidar_port = LaunchConfiguration('lidar_port')
	use_gimbal = LaunchConfiguration('use_gimbal')

	# YDLIDAR — 驱动内联 SDK，参数按型号选择
	lidar = IncludeLaunchDescription(
		PythonLaunchDescriptionSource(
			os.path.join(pkg_lidar, 'launch', 'ydlidar.launch.py')
		),
		launch_arguments={
			'params_file': [os.path.join(pkg_lidar, 'params'), '/', lidar_params],
			'port': lidar_port,
		}.items(),
	)

	# 彩色相机 — 自研 V4L2 节点，独立采集线程，设备与格式自动探测
	camera = IncludeLaunchDescription(
		PythonLaunchDescriptionSource(
			os.path.join(pkg_camera, 'launch', 'camera.launch.py')
		)
	)

	return LaunchDescription([
		DeclareLaunchArgument(
			'lidar_params',
			default_value='X2.yaml',
			description='YDLIDAR 参数文件名 (params/ 目录下, 如 X4.yaml / G2.yaml)',
		),
		DeclareLaunchArgument(
			'lidar_port',
			default_value='/dev/ttyUSB0',
			description='雷达串口设备',
		),
		DeclareLaunchArgument(
			'use_gimbal',
			default_value='true',
			description='是否包含云台（透传给 URDF）',
		),
		lidar,
		TimerAction(period=2.0, actions=[camera]),
	])
