"""Bring up the chassis, default X2 lidar and the robot_webrtc AV/Data nodes.

The legacy AI/camera runtime packages are retired: camera, IMU, audio,
perception and WebRTC live in robot_webrtc_av; control/telemetry live in
robot_webrtc_data.  Nav2 requires a reviewed map supplied explicitly.

Usage:
    ros2 launch robot_bringup demo.launch.py
    ros2 launch robot_bringup demo.launch.py use_webrtc:=false
    ros2 launch robot_bringup demo.launch.py use_webrtc:=true use_av:=false use_data:=true
    ros2 launch robot_bringup demo.launch.py use_navigation:=true map:=/path/to/map.yaml
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
	pkg_bringup = get_package_share_directory('robot_bringup')
	use_webrtc = LaunchConfiguration('use_webrtc')
	use_av = LaunchConfiguration('use_av')
	use_data = LaunchConfiguration('use_data')
	robot_id = LaunchConfiguration('robot_id')
	use_navigation = LaunchConfiguration('use_navigation')
	map_file = LaunchConfiguration('map')
	use_sim_time = LaunchConfiguration('use_sim_time')

	base = IncludeLaunchDescription(
		PythonLaunchDescriptionSource(
			os.path.join(pkg_bringup, 'launch', 'base.launch.py')
		)
	)

	sensors = IncludeLaunchDescription(
		PythonLaunchDescriptionSource(
			os.path.join(pkg_bringup, 'launch', 'sensors.launch.py')
		),
	)

	nav = IncludeLaunchDescription(
		PythonLaunchDescriptionSource(
			os.path.join(pkg_bringup, 'launch', 'navigation.launch.py')
		),
		launch_arguments={
			'map': map_file,
			'use_sim_time': use_sim_time,
		}.items(),
	)

	webrtc = IncludeLaunchDescription(
		PythonLaunchDescriptionSource(PathJoinSubstitution([
			FindPackageShare('robot_webrtc'), 'launch', 'robot_webrtc.launch.py'])
		),
		launch_arguments={
			'use_av': use_av,
			'use_data': use_data,
			'robot_id': robot_id,
		}.items(),
		condition=IfCondition(use_webrtc),
	)

	return LaunchDescription([
		DeclareLaunchArgument(
			'use_webrtc', default_value='true',
			description='Start robot_webrtc AV/Data nodes'),
		DeclareLaunchArgument(
			'use_av', default_value='true',
			description='Start robot_webrtc_av (camera/IMU/audio/encode/WebRTC) when use_webrtc is true'),
		DeclareLaunchArgument(
			'use_data', default_value='true',
			description='Start robot_webrtc_data (control/telemetry/WebRTC) when use_webrtc is true'),
		DeclareLaunchArgument(
			'robot_id', default_value='robot',
			description='Robot id registered with the signaling server'),
		DeclareLaunchArgument(
			'use_navigation', default_value='false',
			description='Start Nav2 localization/navigation with an explicitly supplied reviewed map'),
		DeclareLaunchArgument(
			'map', default_value='',
			description='Reviewed map YAML required when use_navigation is true'),
		DeclareLaunchArgument(
			'use_sim_time', default_value='false',
			description='Use simulation clock for Nav2 when use_navigation is true'),
		base,
		TimerAction(period=3.0, actions=[sensors]),
		TimerAction(period=8.0, actions=[nav], condition=IfCondition(use_navigation)),
		TimerAction(period=12.0, actions=[webrtc], condition=IfCondition(use_webrtc)),
	])
