"""YDLIDAR 驱动启动 (ROS2 Humble)。

发布:
  /scan    sensor_msgs/LaserScan

TF 不在这里发布：base_link -> laser 由 robot_bringup 的 robot_state_publisher
按 URDF 提供，驱动只负责填 frame_id。

Usage:
    ros2 launch robot_ydlidar ydlidar.launch.py
    ros2 launch robot_ydlidar ydlidar.launch.py params_file:=/path/to/X2.yaml
    ros2 launch robot_ydlidar ydlidar.launch.py port:=/dev/ttyUSB1
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
	share_dir = get_package_share_directory('robot_ydlidar')

	params_file = LaunchConfiguration('params_file')
	port = LaunchConfiguration('port')

	return LaunchDescription([
		DeclareLaunchArgument(
			'params_file',
			default_value=os.path.join(share_dir, 'params', 'X2.yaml'),
			description='YDLIDAR 参数文件（按型号选 params/ 下的 yaml）',
		),
		DeclareLaunchArgument(
			'port',
			default_value='/dev/ttyUSB0',
			description='雷达串口设备',
		),
		Node(
			package='robot_ydlidar',
			executable='ydlidar_node',
			name='ydlidar_node',
			output='screen',
			emulate_tty=True,
			parameters=[
				params_file,
				{'port': port},
			],
		),
	])
