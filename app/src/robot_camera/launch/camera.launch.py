"""彩色相机启动 — 自研 V4L2 节点 (robot_camera)。

同一份配置适用于 USB 免驱 (UVC) 相机与 MIPI CSI 摄像头：
  - video_device 留空 -> 自动扫描 /dev/video*，选第一个可采集设备
  - pixel_format 留空 -> 由驱动决定（MIPI 常为 NV12）

发布:
  /camera/image_raw    sensor_msgs/Image      rgb8
  /camera/camera_info  sensor_msgs/CameraInfo

Usage:
    ros2 launch robot_camera camera.launch.py
    ros2 launch robot_camera camera.launch.py video_device:=/dev/video0
    ros2 launch robot_camera camera.launch.py pixel_format:=NV12
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
	pkg_share = get_package_share_directory('robot_camera')
	default_params = os.path.join(pkg_share, 'config', 'camera.yaml')

	params_file = LaunchConfiguration('params_file')
	video_device = LaunchConfiguration('video_device')
	pixel_format = LaunchConfiguration('pixel_format')

	return LaunchDescription([
		DeclareLaunchArgument(
			'params_file',
			default_value=default_params,
			description='参数文件路径',
		),
		DeclareLaunchArgument(
			'video_device',
			default_value='',
			description='V4L2 设备节点，留空自动探测',
		),
		DeclareLaunchArgument(
			'pixel_format',
			default_value='',
			description='像素格式，留空由驱动决定',
		),
		Node(
			package='robot_camera',
			executable='camera_node',
			name='camera',
			parameters=[
				params_file,
				{
					'video_device': video_device,
					'pixel_format': pixel_format,
				},
			],
			output='screen',
		),
	])
