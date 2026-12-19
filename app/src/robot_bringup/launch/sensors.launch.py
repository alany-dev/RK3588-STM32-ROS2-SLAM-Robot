"""Sensor bringup — YDLIDAR X2 lidar.

Algorithm stack:
  - robot_ydlidar (inline YDLidar-SDK): X2 scan on /scan, frame laser

Usage:
    ros2 launch robot_bringup sensors.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    # Reuse the driver launch and its X2.yaml default (frame_id=laser).
    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('robot_ydlidar'), 'launch', 'ydlidar.launch.py')),
    )

    return LaunchDescription([
        lidar,
    ])
