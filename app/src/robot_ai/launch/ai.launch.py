"""AI perception — RKNN object detection + optional obstacle costmap injection.

Usage:
    ros2 launch robot_ai ai.launch.py image_topic:=/camera/color/image_raw
    ros2 launch robot_ai ai.launch.py image_topic:=/camera/image_raw camera_frame:=camera_optical_frame
    ros2 launch robot_ai ai.launch.py enable_obstacle_costmap:=true depth_registered:=true
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('robot_ai')

    enable_oc = LaunchConfiguration('enable_obstacle_costmap', default='false')
    image_topic = LaunchConfiguration('image_topic', default='/camera/color/image_raw')
    camera_frame = LaunchConfiguration('camera_frame', default='')
    depth_topic = LaunchConfiguration('depth_topic', default='/depth/image_raw')
    camera_info_topic = LaunchConfiguration('camera_info_topic', default='/depth/camera_info')
    depth_registered = LaunchConfiguration('depth_registered', default='false')

    return LaunchDescription([
        DeclareLaunchArgument(
            'image_topic', default_value='/camera/color/image_raw',
            description='Camera image topic consumed by the detector'),
        DeclareLaunchArgument(
            'camera_frame', default_value='',
            description='Optional expected image frame_id; empty accepts the source frame'),
        DeclareLaunchArgument(
            'enable_obstacle_costmap', default_value='false',
            description='Start the optional synchronized detection/depth obstacle publisher; Nav2 should default to /scan'),
        DeclareLaunchArgument(
            'depth_topic', default_value='/depth/image_raw',
            description='Registered 16UC1 depth image topic'),
        DeclareLaunchArgument(
            'camera_info_topic', default_value='/depth/camera_info',
            description='CameraInfo for the registered depth image'),
        DeclareLaunchArgument(
            'depth_registered', default_value='false',
            description='Explicitly assert depth pixels are registered to the detector image'),

        Node(
            package='robot_ai',
            executable='object_detector_node',
            name='object_detector',
            parameters=[{
                'model_path': os.path.join(pkg_share, 'model', 'yolov8n_fp16_rk3588.rknn'),
                'conf_threshold': 0.5,
                'nms_threshold': 0.45,
                'publish_annotated_image': True,
                'image_topic': image_topic,
                'camera_frame': camera_frame,
            }],
            output='screen',
        ),

        Node(
            package='robot_ai',
            executable='obstacle_publisher',
            name='obstacle_publisher',
            condition=IfCondition(enable_oc),
            parameters=[{
                'image_topic': image_topic,
                'depth_topic': depth_topic,
                'camera_info_topic': camera_info_topic,
                'depth_registered': depth_registered,
            }],
            output='screen',
        ),
    ])
