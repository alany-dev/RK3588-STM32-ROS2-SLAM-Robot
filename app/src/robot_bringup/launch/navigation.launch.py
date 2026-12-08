"""Nav2 navigation — AMCL + Navfn + DWB + BT.CPP.

Algorithm stack (all open-source, ros-humble-navigation2):
  - map_server:       静态地图加载
  - amcl:             粒子滤波定位 (likelihood_field + KLD采样 + recovery_alpha)
  - planner_server:   Navfn Dijkstra 全局路径
  - controller_server: DWB (Dynamic Window Based) 局部轨迹跟踪
  - smoother_server:  B样条路径平滑
  - velocity_smoother: cmd_vel 加速度限幅
  - bt_navigator:     BT.CPP 行为树调度
  - behavior_server:  backup/drive_on_heading/wait 恢复行为

Usage:
    ros2 launch robot_bringup navigation.launch.py
(map and behavior-tree paths are resolved from the installed package)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
	pkg_bringup = get_package_share_directory('robot_bringup')
	map_file = LaunchConfiguration('map')
	params_file = os.path.join(pkg_bringup, 'config', 'nav2_params.yaml')
	bt_file = os.path.join(pkg_bringup, 'config', 'behavior_tree', 'navigate_simple.xml')
	# Nav2 parameters contain portable placeholders; resolve package-owned resources
	# at launch time so both source and installed workspaces behave identically.
	configured_params = RewrittenYaml(
		source_file=params_file,
		param_rewrites={
			'yaml_filename': map_file,
			'default_nav_to_pose_bt_xml': bt_file,
			'default_nav_through_poses_bt_xml': bt_file,
		},
		convert_types=True,
	)

	nav2 = IncludeLaunchDescription(
		PythonLaunchDescriptionSource(
			os.path.join(get_package_share_directory('nav2_bringup'),
				'launch', 'bringup_launch.py')
		),
		launch_arguments={
			'params_file': configured_params,
			'map': map_file,
			'use_sim_time': 'false',
		}.items(),
	)

	return LaunchDescription([
		DeclareLaunchArgument(
			'map', default_value=os.path.join(pkg_bringup, 'maps', 'map.yaml'),
			description='Full path to the map YAML file'),
		nav2,
	])
