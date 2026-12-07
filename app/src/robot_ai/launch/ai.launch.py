"""AI perception — RKNN object detection.

订阅通用彩色相机话题 (默认 /camera/image_raw)，与相机硬件无关：
USB 免驱相机、MIPI 摄像头都可以，只要话题和 frame_id 对得上。

Usage:
    ros2 launch robot_ai ai.launch.py
    ros2 launch robot_ai ai.launch.py image_topic:=/camera/image_raw
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('robot_ai')

    image_topic = LaunchConfiguration('image_topic')
    frame_id = LaunchConfiguration('frame_id')

    return LaunchDescription([
        DeclareLaunchArgument(
            'image_topic',
            default_value='/camera/image_raw',
            description='彩色图像话题',
        ),
        DeclareLaunchArgument(
            'frame_id',
            default_value='camera_optical_frame',
            description='/detections 使用的坐标系',
        ),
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
                'frame_id': frame_id,
            }],
            output='screen',
        ),
    ])
