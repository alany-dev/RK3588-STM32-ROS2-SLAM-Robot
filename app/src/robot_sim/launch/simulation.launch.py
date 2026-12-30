"""Launch Gazebo Harmonic, ROS bridges and an optional SLAM or Nav2 stack.

Examples::

  ros2 launch robot_sim simulation.launch.py                     # headless Gazebo + SLAM
  ros2 launch robot_sim simulation.launch.py slam:=false          # headless Gazebo only
  ros2 launch robot_sim simulation.launch.py slam:=false navigation:=true
  ros2 launch robot_sim simulation.launch.py gui:=true rviz:=true  # interactive desktop
  ros2 launch robot_sim simulation.launch.py use_webrtc:=true      # Data only, never AV

Gazebo GUI and RViz are off by default so the simulation runs as a headless
server (``gz sim -s``) without needing X11. SLAM mapping and saved-map
localization are separate modes. To test Nav2, save and review a map, then set
``slam:=false navigation:=true`` and optionally provide a reviewed
``map:=/absolute/path/to/map.yaml``.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _validate_modes(context):
    if (LaunchConfiguration('slam').perform(context).lower() == 'true' and
            LaunchConfiguration('navigation').perform(context).lower() == 'true'):
        raise RuntimeError(
            'SLAM mapping and Nav2 localization cannot run together; save a map, '
            'then launch with slam:=false navigation:=true.')
    if LaunchConfiguration('use_av').perform(context).lower() == 'true':
        raise RuntimeError(
            'simulation does not start AV hardware (no camera/IMU/audio/NPU); '
            'use use_av:=false and start robot_webrtc_av only on the real board.')
    return []


def generate_launch_description():
    pkg_dir = get_package_share_directory('robot_sim')
    pkg_bringup = get_package_share_directory('robot_bringup')
    world_file = os.path.join(pkg_dir, 'worlds', 'empty.world')
    xacro_file = os.path.join(pkg_dir, 'urdf', 'robot_sim.xacro')
    gz_sim_launch = os.path.join(
        get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
    nav_launch = os.path.join(pkg_bringup, 'launch', 'navigation.launch.py')

    def _gazebo(context):
        gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
        gz_args = f"{'' if gui else '-s '}-r -v 3 {world_file}"
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_sim_launch),
            launch_arguments={'gz_args': gz_args}.items(),
        )]

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' use_gimbal:=false']), value_type=str)
    state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/sim/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/sim/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/world/empty/model/tars_robot/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model',
        ],
        # robot_state_publisher subscribes to /joint_states; the Gazebo
        # JointStatePublisher topic is scoped to the model. Remap only the
        # ROS side so the simulation exposes the standard joint_states topic.
        remappings=[
            ('/world/empty/model/tars_robot/joint_state', '/joint_states'),
        ],
        output='screen',
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', 'empty', '-name', 'tars_robot',
            '-topic', 'robot_description', '-z', '0.01',
        ],
        output='screen',
    )

    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[os.path.join(pkg_dir, 'config', 'sim_ekf.yaml')],
        remappings=[('odometry/filtered', '/odom')],
        output='screen',
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('slam_toolbox'),
                         'launch', 'online_async_launch.py')),
        launch_arguments={
            'slam_params_file': os.path.join(pkg_dir, 'config', 'mapper_params_sim.yaml'),
            'use_sim_time': 'true',
        }.items(),
        condition=IfCondition(LaunchConfiguration('slam')),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav_launch),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'use_sim_time': 'true',
        }.items(),
        condition=IfCondition(LaunchConfiguration('navigation')),
    )

    def _webrtc(context):
        if LaunchConfiguration('use_webrtc').perform(context).lower() != 'true':
            return []
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('robot_webrtc'),
                'launch', 'robot_webrtc.launch.py')),
            launch_arguments={
                'use_av': 'false',
                'use_data': LaunchConfiguration('use_data'),
                'robot_id': LaunchConfiguration('robot_id'),
            }.items(),
        )]

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg_dir, 'rviz', 'simulation.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'slam', default_value='true',
            description='Start slam_toolbox online mapping; use navigation=false.'),
        DeclareLaunchArgument(
            'navigation', default_value='false',
            description='Start Nav2 localization using a saved map; requires slam:=false.'),
        DeclareLaunchArgument(
            'map', default_value='',
            description='Absolute path to a reviewed saved map YAML, required when navigation:=true.'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='Open the simulation RViz view (requires a display).'),
        DeclareLaunchArgument(
            'gui', default_value='false',
            description='Open the Gazebo GUI; default false runs gz sim -s headless.'),
        DeclareLaunchArgument(
            'use_webrtc', default_value='false',
            description='Start the robot_webrtc Data node only (AV hardware is never started in simulation).'),
        DeclareLaunchArgument(
            'use_data', default_value='true',
            description='Start robot_webrtc_data when use_webrtc is true.'),
        DeclareLaunchArgument(
            'use_av', default_value='false',
            description='Must stay false in simulation; AV hardware is unavailable.'),
        DeclareLaunchArgument(
            'robot_id', default_value='robot',
            description='Robot id for the simulation Data node.'),
        OpaqueFunction(function=_validate_modes),
        OpaqueFunction(function=_webrtc),
        OpaqueFunction(function=_gazebo),
        state_pub,
        bridge,
        TimerAction(period=2.0, actions=[spawn]),
        ekf,
        TimerAction(period=4.0, actions=[slam]),
        TimerAction(period=6.0, actions=[navigation]),
        rviz,
    ])