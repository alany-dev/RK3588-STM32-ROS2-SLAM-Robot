"""Sensor bringup — YDLIDAR X2, with optional Astra Pro Depth + RGB.

Algorithm stack:
  - robot_ydlidar (inline YDLidar-SDK): X2 scan on /scan, frame laser
  - astra_camera (OpenNI2, opt-in):    depth stream /depth/image_raw
  - v4l2_camera (UVC, opt-in):         color stream /camera/color/image_raw

Usage:
    ros2 launch robot_bringup sensors.launch.py
    ros2 launch robot_bringup sensors.launch.py use_astra:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_bringup = get_package_share_directory('robot_bringup')
    use_astra = LaunchConfiguration('use_astra')

    # Reuse the driver launch and its X2.yaml default (frame_id=laser).
    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('robot_ydlidar'), 'launch', 'ydlidar.launch.py')),
    )

    # Astra's base-to-camera mount is hardware-measurement dependent. This
    # launch intentionally does not invent or publish that transform.
    astra_depth = Node(
        package='astra_camera',
        executable='astra_camera_node',
        name='astra_camera',
        parameters=[os.path.join(pkg_bringup, 'config', 'astra_params.yaml')],
        output='screen',
        condition=IfCondition(use_astra),
    )

    # Separate UVC interface; start after OpenNI2 claims its USB interface.
    astra_rgb = Node(
        package='v4l2_camera',
        executable='v4l2_camera_node',
        name='v4l2_camera',
        parameters=[os.path.join(pkg_bringup, 'config', 'astra_rgb.yaml')],
        output='screen',
        remappings=[('/image_raw', '/camera/color/image_raw')],
        condition=IfCondition(use_astra),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_astra', default_value='false',
            description='Start Astra depth/RGB; provide its measured base-to-camera TF separately'),
        lidar,
        TimerAction(period=2.0, actions=[astra_depth]),
        TimerAction(period=5.0, actions=[astra_rgb]),
    ])
