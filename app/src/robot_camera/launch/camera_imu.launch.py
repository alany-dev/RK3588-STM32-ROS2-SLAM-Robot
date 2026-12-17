"""Launch the IMX415 cam0 camera (C++ V4L2 DMABUF + RGA) and MPU6050 IMU nodes."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution(
        [FindPackageShare('robot_camera'), 'config', 'camera_imu.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('video_device', default_value='/dev/video11'),
        DeclareLaunchArgument('frame_id', default_value='mix415_optical_frame'),
        DeclareLaunchArgument('max_fps', default_value='30'),
        DeclareLaunchArgument('camera_info_url', default_value=''),
        DeclareLaunchArgument('calibrate_on_start', default_value='true'),
        DeclareLaunchArgument('calibration_file', default_value=''),
        DeclareLaunchArgument('sync_time_offset_sec', default_value='0.0'),
        Node(
            package='robot_camera', executable='camera_node', name='camera',
            parameters=[params, {
                'video_device': LaunchConfiguration('video_device'),
                'frame_id': LaunchConfiguration('frame_id'),
                'max_fps': LaunchConfiguration('max_fps'),
                'camera_info_url': LaunchConfiguration('camera_info_url'),
                'sync_time_offset_sec': LaunchConfiguration('sync_time_offset_sec'),
            }],
            output='screen',
        ),
        Node(
            package='robot_camera', executable='mpu6050_node', name='mpu6050',
            parameters=[params, {
                'calibrate_on_start': LaunchConfiguration('calibrate_on_start'),
                'calibration_file': LaunchConfiguration('calibration_file'),
            }],
            output='screen',
        ),
    ])
