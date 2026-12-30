# Copyright 2026 alany-dev
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_av = LaunchConfiguration('use_av')
    use_data = LaunchConfiguration('use_data')
    robot_id = LaunchConfiguration('robot_id')
    calibration_mode = LaunchConfiguration('calibration_mode')
    calibration_file = LaunchConfiguration('calibration_file')
    video_device = LaunchConfiguration('video_device')
    image_publish_fps = LaunchConfiguration('image_publish_fps')
    signaling_url = LaunchConfiguration('signaling_url')
    av_device_id = LaunchConfiguration('av_device_id')
    av_device_secret = LaunchConfiguration('av_device_secret')
    data_device_id = LaunchConfiguration('data_device_id')
    data_device_secret = LaunchConfiguration('data_device_secret')
    jwt_secret = LaunchConfiguration('jwt_secret')
    ice_servers = LaunchConfiguration('ice_servers')
    perception_seg_model = LaunchConfiguration('perception_seg_model')
    perception_depth_model = LaunchConfiguration('perception_depth_model')
    config_file = PathJoinSubstitution(
        [FindPackageShare('robot_webrtc'), 'config', 'robot_webrtc.yaml']
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_av', default_value='true'),
        DeclareLaunchArgument('use_data', default_value='true'),
        DeclareLaunchArgument('robot_id', default_value='robot'),
        DeclareLaunchArgument(
            'calibration_mode', default_value='false',
            description='AV calibration/debug mode: raw image/camera_info + imu_debug only'),
        DeclareLaunchArgument(
            'calibration_file', default_value='',
            description='Versioned robot-calibration-v1 YAML loaded by the AV node'),
        DeclareLaunchArgument('video_device', default_value='/dev/video11'),
        DeclareLaunchArgument('image_publish_fps', default_value='5.0'),
        DeclareLaunchArgument(
            'signaling_url', default_value='',
            description='WebSocket signaling URL (e.g. ws://host:8000/ws); empty disables signaling'),
        DeclareLaunchArgument('av_device_id', default_value=''),
        DeclareLaunchArgument(
            'av_device_secret', default_value='',
            description='Injected from deployment configuration; never committed'),
        DeclareLaunchArgument('data_device_id', default_value=''),
        DeclareLaunchArgument(
            'data_device_secret', default_value='',
            description='Injected from deployment configuration; never committed'),
        DeclareLaunchArgument(
            'jwt_secret', default_value='',
            description='Session JWT verification secret injected by deployment configuration'),
        DeclareLaunchArgument('ice_servers', default_value=''),
        DeclareLaunchArgument(
            'perception_seg_model',
            default_value='/opt/robot_webrtc/current/models/yolo26n-seg-rk3588.rknn'),
        DeclareLaunchArgument(
            'perception_depth_model',
            default_value='/opt/robot_webrtc/current/models/yolo26n-depth-640x480-int8.rknn'),
        Node(
            package='robot_webrtc',
            executable='robot_webrtc_av',
            name='robot_webrtc_av',
            condition=IfCondition(use_av),
            output='screen',
            parameters=[config_file, {
                'robot_id': robot_id,
                'calibration_mode': calibration_mode,
                'calibration_file': calibration_file,
                'video_device': video_device,
                'image_publish_fps': image_publish_fps,
                'signaling_url': signaling_url,
                'signaling_device_id': av_device_id,
                'signaling_secret': av_device_secret,
                'ice_servers': ice_servers,
                'perception_seg_model': perception_seg_model,
                'perception_depth_model': perception_depth_model,
            }],
        ),
        Node(
            package='robot_webrtc',
            executable='robot_webrtc_data',
            name='robot_webrtc_data',
            condition=IfCondition(use_data),
            output='screen',
            parameters=[config_file, {
                'robot_id': robot_id,
                'signaling_url': signaling_url,
                'signaling_device_id': data_device_id,
                'signaling_secret': data_device_secret,
                'jwt_secret': jwt_secret,
                'ice_servers': ice_servers,
            }],
        ),
    ])
