"""Bring up the chassis and default X2 lidar, with optional Astra, AI and Nav2.

Astra and AI require their camera SDK/runtime and measured camera extrinsics.
Nav2 requires a reviewed map supplied explicitly by the caller.

Usage:
    ros2 launch robot_bringup demo.launch.py
    ros2 launch robot_bringup demo.launch.py use_astra:=true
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
	use_astra = LaunchConfiguration('use_astra')
	use_ai = LaunchConfiguration('use_ai')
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
		launch_arguments={'use_astra': use_astra}.items(),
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

	ai = IncludeLaunchDescription(
		PythonLaunchDescriptionSource(PathJoinSubstitution([
			FindPackageShare('robot_ai'), 'launch', 'ai.launch.py'])
		)
	)

	return LaunchDescription([
		DeclareLaunchArgument(
			'use_astra', default_value='false',
			description='Start optional Astra RGB-D sensor; install its vendor driver first'),
		DeclareLaunchArgument(
			'use_ai', default_value='false',
			description='Start optional RKNN detector; requires RKNN runtime and camera topics'),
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
		TimerAction(period=12.0, actions=[ai], condition=IfCondition(use_ai)),
	])
