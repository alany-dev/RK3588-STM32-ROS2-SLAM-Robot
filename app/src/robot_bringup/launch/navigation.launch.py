"""Run Nav2 with a caller-supplied, reviewed map.

Use ``use_sim_time:=true`` when the robot is running in Gazebo. The launch
rewrites the Nav2 parameter file so every node shares the selected clock.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml


def _require_map(context):
    map_path = LaunchConfiguration('map').perform(context)
    if not map_path:
        raise RuntimeError(
            'Pass map:=/absolute/path/to/map.yaml (save and review a map before localization).')
    if not os.path.isabs(map_path):
        raise RuntimeError(f'Nav2 map path must be absolute: {map_path}')
    if not os.path.isfile(map_path):
        raise RuntimeError(f'Nav2 map file does not exist: {map_path}')
    return []


def generate_launch_description():
    pkg_bringup = get_package_share_directory('robot_bringup')
    nav2_launch = os.path.join(
        get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py')

    params_file = RewrittenYaml(
        source_file=os.path.join(pkg_bringup, 'config', 'nav2_params.yaml'),
        param_rewrites={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'yaml_filename': LaunchConfiguration('map'),
        },
        convert_types=True,
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_launch),
        launch_arguments={
            'params_file': params_file,
            'map': LaunchConfiguration('map'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            # Prevent the parent simulation's lowercase slam:=false value from
            # reaching Nav2's PythonExpression-based condition as an undefined name.
            'slam': 'False',
            'use_localization': 'True',
            'use_composition': 'True',
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'map', default_value='',
            description='Absolute path to a reviewed map YAML; required before localization.'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use the Gazebo /clock when running the simulation.'),
        OpaqueFunction(function=_require_map),
        nav2,
    ])
