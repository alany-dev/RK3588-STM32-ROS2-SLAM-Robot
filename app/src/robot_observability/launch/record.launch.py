"""bag 录制：MCAP 默认存储 + zstd 预置压缩 + 可选服务录制。

Jazzy 的 rosbag2 相对 Humble 的几处关键变化，这里都用上了：

1. 默认存储是 MCAP（不再是 sqlite3）。MCAP 自带内嵌 metadata，
   单文件即可被第三方工具读取，不必附带 metadata.yaml。
2. --storage-preset-profile：fastwrite / zstd_fast / zstd_small 三档
   预设，省去手工拼 --compression-mode/--compression-format。
3. --all-services / --services：服务数据也能录（依赖 Service Introspection，
   Iron 引入、Jazzy 补上 CLI）。排查"服务到底有没有被调用"时非常有用。
4. --max-bag-size / --max-bag-duration：长时录制自动分卷。

Usage:
    ros2 launch robot_observability record.launch.py
    ros2 launch robot_observability record.launch.py group:=debug preset:=zstd_small
    ros2 launch robot_observability record.launch.py services:=true max_bag_size_mb:=2048
"""

import os
from datetime import datetime

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration

# 按用途分组的录制话题集合。分组的目的是减小体积——全量录一晚上的
# /camera/image_raw 能吃掉上百 GB。
TOPIC_GROUPS = {
    # 传感器原数据：回放最真实，也最占空间
    'sensors': [
        '/scan', '/imu', '/camera_imu',
        '/camera/image_raw', '/camera/camera_info',
        '/joint_states', '/tf', '/tf_static', '/clock',
    ],
    # 导航与定位：调 Nav2 参数时最常用，体积可控
    'nav': [
        '/scan', '/odom', '/odom_gz', '/cmd_vel',
        '/map', '/map_updates', '/amcl_pose',
        '/tf', '/tf_static', '/clock',
    ],
    # 排查问题：导航 + 诊断 + 日志，适合复盘故障
    'debug': [
        '/scan', '/imu', '/odom', '/cmd_vel',
        '/map', '/tf', '/tf_static', '/clock',
        '/diagnostics', '/statistics', '/rosout',
    ],
}

# sensors + nav 的并集去重，作为默认分组
_ALL = list(dict.fromkeys(TOPIC_GROUPS['sensors'] + TOPIC_GROUPS['nav']))
TOPIC_GROUPS['all'] = _ALL


def _record(context, *args, **kwargs):
    bag_dir = LaunchConfiguration('bag_dir').perform(context)
    name = LaunchConfiguration('bag_name').perform(context)
    group = LaunchConfiguration('group').perform(context)
    storage = LaunchConfiguration('storage').perform(context)
    preset = LaunchConfiguration('preset').perform(context)
    max_size = LaunchConfiguration('max_bag_size_mb').perform(context)
    max_duration = LaunchConfiguration('max_bag_duration_s').perform(context)
    services = LaunchConfiguration('services').perform(context).lower() in ('1', 'true', 'yes')

    if not name:
        name = 'obs_' + datetime.now().strftime('%Y%m%d_%H%M%S')

    topics = TOPIC_GROUPS.get(group)
    if topics is None:
        raise RuntimeError(
            f"未知分组 '{group}'，可选: {', '.join(sorted(TOPIC_GROUPS))}")

    cmd = ['ros2', 'bag', 'record', '-o', os.path.join(bag_dir, name), '-s', storage]

    # storage-preset-profile 只对 MCAP 有意义
    if storage == 'mcap' and preset and preset != 'none':
        cmd += ['--storage-preset-profile', preset]

    if max_size and int(max_size) > 0:
        cmd += ['--max-bag-size', str(int(max_size) * 1024 * 1024)]
    if max_duration and int(max_duration) > 0:
        cmd += ['--max-bag-duration', max_duration]

    if services:
        # 服务录制依赖 Service Introspection，会额外订阅所有服务
        cmd += ['--all-services']

    # Jazzy 起位置参数形式的 topic 列表已废弃，必须走 --topics
    cmd += ['--topics'] + topics

    return [ExecuteProcess(cmd=cmd, output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'bag_dir', default_value=os.path.expanduser('~/ros2_bags'),
            description='bag 输出目录'),
        DeclareLaunchArgument(
            'bag_name', default_value='',
            description='bag 名前缀，留空则用 obs_<时间戳>'),
        DeclareLaunchArgument(
            'group', default_value='all',
            description='录制分组: all / sensors / nav / debug'),
        DeclareLaunchArgument(
            'storage', default_value='mcap',
            description='存储后端: mcap (Jazzy 默认) 或 sqlite3'),
        DeclareLaunchArgument(
            'preset', default_value='zstd_fast',
            description='MCAP 压缩预设: none / fastwrite / zstd_fast / zstd_small'),
        DeclareLaunchArgument(
            'max_bag_size_mb', default_value='1024',
            description='单卷大小上限 (MB)，0 表示不分卷'),
        DeclareLaunchArgument(
            'max_bag_duration_s', default_value='0',
            description='单卷时长上限 (秒)，0 表示不限'),
        DeclareLaunchArgument(
            'services', default_value='false',
            description='是否同时录制服务数据 (--all-services)'),
        OpaqueFunction(function=_record),
    ])
