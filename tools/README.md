# Tools — PC ↔ RK3588 常用命令速查

## 部署代码到 RK3588

```bash
# PC: 打包 src/ 并启动 HTTP 服务
cd ~/code/RK3588-STM32-ROS2-SLAM-Robot
tools/serve_app.sh

# RK3588: 拉取源码 (只替换 src/，不动 build/install/)
/root/fetch_app.sh 192.168.0.129:8080

# 编译
cd /app
source /opt/ros/humble/setup.bash
colcon build
source /app/install/setup.bash

# 只编译指定包
colcon build \
  --packages-select robot_bringup
```

> 注意: `fetch_app.sh` 只更新 src/，STM32 固件需单独烧录（ST-Link + Keil MDK）。

## 真机启动 (RK3588)

```bash
source /app/install/setup.bash

# ★ 一键 demo 
ros2 launch robot_bringup demo.launch.py

# --- 或分步启动 ---
# 终端1: 底盘 + EKF
ros2 launch robot_bringup base.launch.py

# 终端2: 传感器
ros2 launch robot_bringup sensors.launch.py

# 终端3: SLAM 建图
ros2 launch robot_bringup slam.launch.py

# 终端3: 导航 (map 已内置)
ros2 launch robot_bringup navigation.launch.py

# 终端4：启动ai 推理
ros2 launch robot_ai ai.launch.py
```

## 快速杀进程

```bash
bash /app/src/tools/kill_ros2.sh
```

## 导航控制

```bash
# 设初始位姿 (AMCL 丢失时)
ros2 topic pub /initialpose geometry_msgs/msg/PoseWithCovarianceStamped "{
  header: {frame_id: 'map'},
  pose: {
    pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {z: 0.0, w: 1.0}},
    covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.0685]
  }
}" --once

# 发导航目标
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{
  pose: {
    header: {frame_id: 'map'},
    pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {z: 0.0, w: 1.0}}
  }
}" --feedback

# 取消导航
ros2 action cancel /navigate_to_pose

# Rviz2: Fixed Frame=map, Map Durability=Transient Local
```

## 巡航脚本 (PC 端执行)

```bash
cd ~/code/RK3588-STM32-ROS2-SLAM-Robot/tools

# 跑一圈 4 个途经点
python3 patrol.py

# 无限循环
python3 patrol.py --loop 
```

途经点坐标见 `patrol.py` 内 WAYPOINTS 定义。PC 端需安装 `ros-humble-navigation2`。

## 手柄遥控 (PC 端)

```bash
# 终端1: 手柄 → /joy (100Hz autorepeat)
ros2 run joy joy_node --ros-args -p dev:="/dev/input/js1" \
  -p autorepeat_rate:=100.0 -p coalesce_interval:=0.005

# 终端2: /joy → /cmd_vel
ros2 run teleop_twist_joy teleop_node \
  --ros-args --params-file ~/code/RK3588-STM32-ROS2-SLAM-Robot/tools/betop_gamepad.yaml
```

手柄模式: X (Xbox 360)，按 HOME 切换，X 灯亮。
松 RT = 刹车。

## CAN Gateway (RK3588 端)

```bash
source /app/install/setup.bash
ros2 run robot_can_gateway can_gateway_node
```

## 实时优先级授权 (首次部署必做)

`can_gateway_node` 内部调用 `pthread_setschedparam(SCHED_FIFO)` 设置线程实时优先级，
`ekf_node` 通过 launch prefix `chrt -f` 设置。这两个操作都需要 `CAP_SYS_NICE` 权限，
否则会降级为普通 SCHED_OTHER 调度。

```bash
# 每次 colcon build 后需重新执行 (install 目录下的二进制被覆盖)
sudo setcap cap_sys_nice=ep /app/lib/robot_can_gateway/can_gateway_node
sudo setcap cap_sys_nice=ep /opt/ros/humble/lib/robot_localization/ekf_node

# 验证
getcap /app/lib/robot_can_gateway/can_gateway_node
# 应输出: /app/lib/robot_can_gateway/can_gateway_node cap_sys_nice=ep

getcap /opt/ros/humble/lib/robot_localization/ekf_node
# 应输出: /opt/ros/humble/lib/robot_localization/ekf_node cap_sys_nice=ep
```

> `=ep`: e=进程启动后立即可用, p=允许加入 effective 集合。
> 比 `sudo` 或 `chmod u+s` 更安全——**只给这一个权限，遵循最小权限原则**。

**优先级层级** (SCHED_FIFO 数值越大优先级越高):

| 线程 | 调度策略 | 优先级 | 设置方式 |
|------|---------|:---:|---------|
| CAN read thread | SCHED_FIFO | 80 | `pthread_setschedparam` (代码内) |
| CAN executor thread | SCHED_FIFO | 75 | `pthread_setschedparam` (代码内) |
| EKF node | SCHED_FIFO | 70 | `chrt -f` (launch prefix) |
| IRQ threads | SCHED_FIFO | 50 | PREEMPT_RT 自动 |
| Nav2/SLAM/NPU/... | SCHED_OTHER | 0 | 默认 |

```bash
# 运行时确认线程优先级
ps -eL -o tid,cls,rtprio,comm | grep -E "can_gateway|ekf_node"
# cls=FF = SCHED_FIFO, rtprio=优先级数字
```

## 调试命令 (RK3588)

```bash
# 看里程计
ros2 topic echo /odom --no-arr

# 看 IMU
ros2 topic echo /imu --no-arr

# 看诊断 (帧率/心跳/滴答)
ros2 topic echo /diagnostics --once

# 看 CAN 原始帧
candump can0

# 发单条 CAN 帧
cansend can0 101#6400000064000000     # 0x101 四轮 100mm/s

# 发 /cmd_vel (50Hz 原地转)
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 1.0}}" --rate 50

# CAN 接口状态
ip -details link show can0
```

## 编译 (RK3588)

```bash
cd /app
source /opt/ros/humble/setup.bash
colcon build
source /app/install/setup.bash
```

## 常用 topic 检查

```bash
ros2 topic list                    # 所有话题
ros2 topic hz /odom                # /odom 发布频率
ros2 topic hz /joy                 # 手柄发布频率
ros2 topic info /cmd_vel           # 话题 QoS 和发布者
```

## 系统服务 (RK3588)

```bash
systemctl status can_gateway       # 查看 CAN Gateway 服务
systemctl stop can_gateway         # 停止 (手动调试时用)
systemctl start can_gateway        # 启动
```

## 网络 (PC ↔ RK3588)

```bash
# PC IP
ip -4 addr show | grep inet

# RK3588 IP (通常 192.168.137.10 有线 / 192.168.0.x WiFi)
ip -4 addr show | grep inet

# 互 ping
ping 192.168.0.129
```

## 标定

### 轮径 (WHEEL_RADIUS)

```bash
# 1. 标记 1m 起点/终点
# 2. 重启节点归零
pkill can_gateway_node && ros2 run robot_can_gateway can_gateway_node &
# 3. 手柄推直线到终点
# 4. 读数 / 1m → 修正 WHEEL_RADIUS *= d_actual / d_odom
ros2 topic echo /odom --once | grep "position:" | grep "x:"
```

### 协方差 (twist.covariance)

```bash
# 直线速度方差 → twist.covariance[0]
tools/calib_linear.sh 0.3

# 角速度方差 → twist.covariance[35]
tools/calib_angular.sh 0.5
```

### 陀螺零偏验证 (RK3588)

```bash
# 静止时 gyro z 应 < 0.005 rad/s
ros2 topic echo /imu --no-arr --once | grep -A3 angular_velocity
```

### 标定结果 (2026-06-20, 陀螺校准后)

| 参数 | 值 | 方法 |
|------|-----|------|
| gyro_bias | STM32 启动 200 帧采样 | 静止 1s, Gz 0.6→<0.2°/s |
| WHEEL_BASE | 0.275m | 卷尺实测 (±3mm) |
| WHEEL_RADIUS | 0.0323m | 直线 1m×3 平均 (复验有效) |
| WHEEL_BALANCE | **0.005** | ~~0.001~~ 地面打滑肉眼标定 (B=0.004偏左 B=0.006偏右→0.005) |
| twist.cov[0] | 0.0226 | 0.3m/s 方差 (复验有效) |
| twist.cov[35] | 0.0613 | 0.5rad/s 方差 (复验有效) |

> 旧 BALANCE=0.003 在用轮速差对冲陀螺假旋转信号，陀螺校准后仅需 0.001。

## 彩色相机 (RK3588)

相机硬件不绑定型号，由自研包 `robot_camera` 驱动：直接走 Linux V4L2 mmap
流式采集，不依赖 `v4l2_camera` / OpenCV。同一份代码同时支持：

| 接入方式 | 设备节点 | 常见像素格式 |
|----------|----------|--------------|
| USB 免驱 (UVC) | `/dev/videoN` | YUYV / MJPG |
| MIPI CSI-2 | `/dev/videoN`（内核驱动暴露） | NV12 / NV16 / I420 |

`video_device` 与 `pixel_format` 都留空时，节点自动扫描 `/dev/video*`
挑第一个可采集设备，并由驱动决定格式——换相机通常不用改配置。

```bash
# 经 bringup 启动 (推荐, 含雷达)
ros2 launch robot_bringup sensors.launch.py

# 只起相机
ros2 launch robot_camera camera.launch.py

# 指定设备 / 格式 (自动探测不适用时)
ros2 launch robot_camera camera.launch.py video_device:=/dev/video0 pixel_format:=NV12

# 或直接跑节点
ros2 run robot_camera camera_node --ros-args \
  -p video_device:="" \
  -p pixel_format:="" \
  -p image_width:=640 -p image_height:=480 \
  -p framerate:=30.0 &
```

### 调试

```bash
# 列出所有视频设备及其支持的格式
v4l2-ctl --list-devices
v4l2-ctl -d /dev/video0 --list-formats-ext

# 查看 topic
ros2 topic list | grep image
ros2 topic hz /camera/image_raw            # ~30Hz
ros2 topic echo /camera/image_raw --qos-reliability reliable --once

# 改默认参数: app/src/robot_camera/config/camera.yaml
# (video_device / pixel_format / image_width / image_height / framerate)
```

### 已知问题

- **MJPG 需要 libjpeg**: 编译时找不到 `libjpeg-dev` 则 MJPG 不可用，
  节点会明确报错并列出设备支持的格式。UVC 相机建议 YUYV，MIPI 用 NV12。
- **设备号会漂移**: `/dev/videoN` 随插拔或驱动加载顺序变化。长期部署建议
  加 udev 规则固定成 `/dev/camera0` 之类，再写进 `camera.yaml`。
- **内参默认是估算值**: 未填 `camera_fx/fy/cx/cy` 时按 90° FOV 估算并打印
  WARN，仅够 RViz 显示；做测距/投影前必须标定后替换。
- **MIPI 需要内核驱动**: RK3588 的 CSI 摄像头依赖 rkisp/rkcif 驱动与设备树
  配置，驱动没起来时 `/dev/video*` 不会出现。

## YDLIDAR X2 (RK3588)

**驱动**: `robot_ydlidar`（适配上游 ydlidar_ros2_driver），YDLidar-SDK 以源码
内联在 `app/src/robot_ydlidar/sdk/`，**不需要**系统预装 `ydlidar_sdk`。

X2/X2L 参数：115200 baud、单通道、sample_rate 3、量程 0.1~12m。

```bash
# 确认串口
ls /dev/ttyUSB0

# 单跑验证
ros2 launch robot_ydlidar ydlidar.launch.py
# 或直接跑节点
ros2 run robot_ydlidar ydlidar_node --ros-args \
  --params-file $(ros2 pkg prefix robot_ydlidar)/share/robot_ydlidar/params/X2.yaml

# 验证
ros2 topic hz /scan
ros2 topic echo /scan --no-arr --once | grep frame_id   # 应为 'laser'
```

### 换型号

`params/` 下按型号选文件，经 bringup 启动时覆盖参数即可：

```bash
ros2 launch robot_bringup sensors.launch.py lidar_params:=X4.yaml
```

常见型号对照（`lidar_params` / 波特率 / sample_rate / 单通道 / 量程）：

| 型号 | yaml | baudrate | sample_rate | isSingleChannel | range |
|------|------|----------|-------------|-----------------|-------|
| X2 / X2L | `X2.yaml` | 115200 | 3 | true | 0.1~12m |
| X4 | `X4.yaml` | 128000 | 5 | false | 0.1~12m |
| X4-Pro | `X4-Pro.yaml` | 128000 | 5 | true | 0.1~12m |
| G2 | `G2.yaml` | 230400 | 4 | false | 0.1~16m |
| G4 | `G4.yaml` | 230400 | 9 | false | 0.1~16m |
| G6 | `G6.yaml` | 512000 | 18 | false | 0.1~25m |
| TG 系列 | `TG.yaml` | 512000 | 20 | false | 0.01~50m |

### 权限与固定设备名

默认用 `/dev/ttyUSB0`。串口权限不足时把用户加入 `dialout` 组，或跑
`startup/initenv.sh` 安装 udev 规则生成 `/dev/ydlidar` 软链接：

```bash
sudo usermod -aG dialout $USER        # 重新登录生效
sudo bash $(ros2 pkg prefix robot_ydlidar)/share/robot_ydlidar/startup/initenv.sh
# 之后可把 port 改成 /dev/ydlidar，避免 USB 插拔导致设备号变化
```

> frame_id `laser`，与 URDF link 名一致，TF 由 robot_state_publisher 发布，
> 驱动不再起 static_transform_publisher。内核需开启 `CONFIG_USB_SERIAL_CH341=y`。

## TF 调试 (RK3588)

```bash
# 验证 TF 树: map → odom → base_footprint → base_link → laser/camera/imu
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo odom laser
```

## Gazebo 仿真 (PC)

### 依赖

```bash
sudo apt install ros-humble-nav2-bringup
```

### 编译

```bash
cd ~/code/RK3588-STM32-ROS2-SLAM-Robot/app
colcon build --packages-select robot_sim
source install/setup.bash
```

### SLAM 建图

```bash
# 启动仿真 + SLAM
ros2 launch robot_sim simulation.launch.py

# 键盘遥控 (i前进 ,后退 j左转 l右转)
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 手柄遥控
ros2 run joy joy_node --ros-args -p dev:="/dev/input/js1"
ros2 run teleop_twist_joy teleop_node \
  --ros-args --params-file tools/betop_gamepad.yaml
```

走一圈覆盖所有区域，最后回到起点触发回环。

### 保存地图

```bash
ros2 run nav2_map_server map_saver_cli -f ~/sim_map
# 生成 ~/sim_map.yaml + ~/sim_map.pgm
```

### Nav2 导航 (加载已保存地图)

```bash
# 终端1: 仿真 (关闭 SLAM, Nav2 自带 AMCL)
ros2 launch robot_sim simulation.launch.py slam:=false

# 终端2: Nav2 (map_server + AMCL + planner + controller)
ros2 launch nav2_bringup bringup_launch.py \
  map:=/home/ww/sim_map.yaml \
  use_sim_time:=true \
  slam:=False

# 终端3: Rviz
rviz2
```

**Rviz 操作:**

1. Fixed Frame → `map`
2. Add → `/map` `/scan` `/plan` `/local_plan`
3. 工具栏 "2D Pose Estimate"(紫色箭头) → 地图上拖箭头给初始位姿
4. 工具栏 "Nav2 Goal"(红色旗帜) → 地图上拖箭头选目标

> Goal 拖拽不触发时用命令行:
> `ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: 2.0, y: 0.0}, orientation: {z: 0.0, w: 1.0}}}}"`

### 验证

```bash
ros2 action list | grep nav
ros2 topic echo /cmd_vel --once     # Nav2 输出给机器人
ros2 topic echo /plan --once 2>&1 | head -5
```

### TF 调试

```bash
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo map laser
```

| 文件 | 用途 | 位置 |
|------|------|------|
| `robot.xacro` | 核心 URDF (真机/仿真共用) | RK3588/PC |
| `robot_sim.xacro` | 仿真 wrapper (=robot.xacro+robot.gazebo) | PC |
| `robot.gazebo` | Gazebo 插件+材质+摩擦 | PC |
| `robot.sdf` | 旧 SDF 模型 (已废弃) | — |

## 可观测性 (Jazzy)

`robot_observability` 把 Jazzy 的几项新能力接进本项目：话题健康诊断、MCAP 录制、LTTng 追踪。

### 话题健康诊断

把"某个话题是否还活着、频率对不对"变成 `/diagnostics` 上的结构化数据，
而不是靠人肉 `ros2 topic hz`。

```bash
# 真车阈值
ros2 launch robot_observability observability.launch.py

# 仿真阈值 (监控 /clock, 判 RTF)
ros2 launch robot_observability observability.launch.py profile:=sim

# 顺带拉起 rqt 工具组 (console / runtime_monitor / graph / topic)
ros2 launch robot_observability observability.launch.py rqt:=true
```

```bash
# 看诊断结果
ros2 topic echo /diagnostics
# 只看非 OK 的
ros2 topic echo /diagnostics --field status
```

每项诊断的含义：

| 诊断名 | level 含义 |
|--------|-----------|
| `<topic>` | 频率低于 `min_hz` / 高于 `max_hz` / 超时未收到 → WARN |
| `process` | 节点自身 VmRSS 与线程数 (取自 `/proc/self/status`) |
| `sim_time` | 采样 `/clock` 计算 `realtime_factor`，低于 `rtf_warn_low` 说明算力不足 |
| `summary` | 汇总：几个话题从未收到、几个不健康 |

阈值配置在 `app/src/robot_observability/config/observability*.yaml`，
`topic_specs` 每行格式为 `话题;消息类型;最低频率;最高频率;超时秒`：

```yaml
topic_specs:
  - "/scan;sensor_msgs/msg/LaserScan;5.0;15.0;1.0"
  - "/imu;sensor_msgs/msg/Imu;50.0;200.0;0.5"
```

支持的类型：LaserScan / Imu / Image / CameraInfo / JointState / Odometry /
OccupancyGrid / Twist / Clock。

> 注意：`topic_specs` 不要通过命令行传空列表。
> `ros2 run ... --ros-args -p topic_specs:=[]` 会抛
> `InvalidParameterValueException` 直接退出——想关掉话题监控就把该键从 YAML 删掉。

另外开了 `{date_time_with_ms}` 日志占位符（Jazzy 新增，Humble 只有秒级 epoch）：

```bash
ros2 launch robot_observability observability.launch.py
# [INFO] [2026-12-07 23:05:03.129] [diagnostics_node]: ...
```

### MCAP 录制

Jazzy 起 rosbag2 的默认存储是 **MCAP**（不再是 sqlite3），单文件自带 metadata，
不需要 `metadata.yaml` 也能被 Foxglove / `mcap` CLI 直接读。

```bash
# 默认: MCAP + zstd_fast 压缩 + sensors 分组
ros2 launch robot_observability record.launch.py

# 调 Nav2 参数时录导航相关话题
ros2 launch robot_observability record.launch.py group:=nav

# 复盘故障: 导航 + 诊断 + rosout
ros2 launch robot_observability record.launch.py group:=debug

# 高压缩比 / 不限体积 / 按时间分卷
ros2 launch robot_observability record.launch.py preset:=zstd_small max_bag_size_mb:=0
ros2 launch robot_observability record.launch.py max_bag_duration_s:=300

# 连服务调用一起录 (依赖 Service Introspection)
ros2 launch robot_observability record.launch.py services:=true
```

`preset` 可选 `none / fastwrite / zstd_fast / zstd_small`（仅 MCAP 有效）。

```bash
# 检查产物
ros2 bag info ~/ros2_bags/obs_xxx
# Storage id: mcap / Compression: zstd / Messages: N

# 回放 (带速率与循环)
ros2 bag play ~/ros2_bags/obs_xxx --rate 0.5 --loop
```

### LTTng 追踪

需要先装 `ros-jazzy-ros2trace`、`ros-jazzy-tracetools-launch`、`lttng-tools`
（`docker/Dockerfile.jazzy` 里已加，但镜像需重建）。

```bash
ros2 launch robot_observability trace.launch.py
# 缺包时不会失败，只打印安装指引
```

```bash
# 追踪 session 与产物
lttng list -u
babeltrace2 ~/.ros/tracing/<session> | head
```

### 仿真里一并打开

`simulation.launch.py` 与 `demo.launch.py` 都有 `observe` / `record` 开关：

```bash
ros2 launch robot_sim simulation.launch.py observe:=true record:=true
ros2 launch robot_bringup demo.launch.py observe:=true
```

包未安装时会静默跳过，不会因为少一个包导致整条启动链失败。

