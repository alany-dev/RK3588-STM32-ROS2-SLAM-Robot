"""Run Nav2 with a caller-supplied, reviewed map.

Use ``use_sim_time:=true`` when the robot is running in Gazebo. The launch
rewrites the Nav2 parameter file so every node shares the selected clock.

Motion authority belongs to robot_webrtc_data, which sits between Nav2 and the
chassis:

    controller_server --/cmd_vel_nav--> robot_webrtc_data --/cmd_vel_selected-->
    velocity_smoother --/cmd_vel_smoothed--> collision_monitor --/cmd_vel-->
    can_gateway

Upstream nav2_bringup remaps the controller server output and the smoother
input to the same name, so ``nav2_navigation_launch.py`` (vendored from
nav2_bringup, one remap changed) points the smoother input at
``/cmd_vel_selected``. Docking stays out of the stack: it drives the same
smoother input without going through the arbiter, and this robot has no dock.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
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
    source_params = os.path.join(pkg_bringup, 'config', 'nav2_params.yaml')
    localization_launch = os.path.join(get_package_share_directory('nav2_bringup'),
                                       'launch', 'localization_launch.py')
    navigation_launch = os.path.join(pkg_bringup, 'launch', 'nav2_navigation_launch.py')

    params_file = RewrittenYaml(
        source_file=source_params,
        param_rewrites={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'yaml_filename': LaunchConfiguration('map'),
        },
        convert_types=True,
    )

    # bringup_launch.py cannot be used as-is: it includes upstream
    # navigation_launch.py, which puts the arbiter seam back on the wrong name.
    # The three groups below are the same sequence with our navigation launch.
    container = Node(
        package='rclcpp_components',
        executable='component_container_isolated',
        name='nav2_container',
        output='screen',
        parameters=[params_file],
        # Keep the container namespaced like nav2_bringup does.
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
    )
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(localization_launch),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'namespace': '',
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'autostart': 'True',
            'params_file': params_file,
            'use_composition': 'True',
            'container_name': 'nav2_container',
        }.items(),
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(navigation_launch),
        launch_arguments={
            'namespace': '',
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'autostart': 'True',
            'params_file': params_file,
            'use_composition': 'True',
            'container_name': 'nav2_container',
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
        container,
        localization,
        navigation,
    ])
