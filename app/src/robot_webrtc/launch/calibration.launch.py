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
"""AV calibration/debug mode.

Starts only robot_webrtc_av with calibration_mode:=true: encoding, perception,
audio, WebRTC and EIS are disabled; /robot_webrtc/av/image_raw,
/robot_webrtc/av/camera_info and /robot_webrtc/av/imu_debug are published for
the robot_calibration tools.  Stop robot_webrtc_av.service (or the user unit)
before starting this launch: the AV node holds an exclusive device lock so the
runtime and calibration mode can never open the camera/IMU concurrently.

Example:
  ros2 launch robot_webrtc calibration.launch.py \
      calibration_file:=/home/cat/robot-calibration/calibration.yaml
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    calibration_file = LaunchConfiguration('calibration_file')
    video_device = LaunchConfiguration('video_device')
    image_publish_fps = LaunchConfiguration('image_publish_fps')
    robot_id = LaunchConfiguration('robot_id')
    return LaunchDescription([
        DeclareLaunchArgument(
            'calibration_file', default_value='',
            description='Versioned robot-calibration-v1 YAML to load'),
        DeclareLaunchArgument('video_device', default_value='/dev/video11'),
        DeclareLaunchArgument('image_publish_fps', default_value='10.0'),
        DeclareLaunchArgument('robot_id', default_value='robot'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('robot_webrtc'), 'launch', 'robot_webrtc.launch.py'])),
            launch_arguments={
                'use_av': 'true',
                'use_data': 'false',
                'calibration_mode': 'true',
                'calibration_file': calibration_file,
                'video_device': video_device,
                'image_publish_fps': image_publish_fps,
                'robot_id': robot_id,
            }.items(),
        ),
    ])
