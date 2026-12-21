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
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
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
    use_av = LaunchConfiguration("use_av")
    use_data = LaunchConfiguration("use_data")
    robot_id = LaunchConfiguration("robot_id")
    config_file = PathJoinSubstitution(
        [FindPackageShare("robot_webrtc"), "config", "robot_webrtc.yaml"]
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_av", default_value="true"),
        DeclareLaunchArgument("use_data", default_value="true"),
        DeclareLaunchArgument("robot_id", default_value="robot"),
        Node(
            package="robot_webrtc",
            executable="robot_webrtc_av",
            name="robot_webrtc_av",
            condition=IfCondition(use_av),
            output="screen",
            parameters=[config_file, {"robot_id": robot_id}],
        ),
        Node(
            package="robot_webrtc",
            executable="robot_webrtc_data",
            name="robot_webrtc_data",
            condition=IfCondition(use_data),
            output="screen",
            parameters=[config_file, {"robot_id": robot_id}],
        ),
    ])
