# Tools — PC ↔ RK3588 常用命令速查

## 部署代码到 RK3588

```bash
# VMware 仓库根目录运行：只同步 CAN gateway 与 MCP2515 overlay 到板端隔离目录，
# 并完成 Jazzy 构建、协议测试和活动 overlay 合并验证。
bash tools/sync_build_can_gateway.sh
```

板端 CAN 工作区固定为 `/home/cat/work/robot-can-gateway`，不会覆盖其他应用源码。STM32 固件单独使用 `stm32/self-prj` 的 CMake Debug preset 和 J-Link CLI 流程构建/调试。

### 安装 MCP2515 overlay

同步脚本完成后，在板端执行一次安装。脚本会检查当前内核模块、uEnv 条目、合并后的 SPI0/MCP2515/GPIO4_B6/8 MHz 属性，并备份活动 DTB 与 uEnv。它只安装 overlay，不修改 uEnv 或重启：

```bash
sudo bash /home/cat/work/robot-can-gateway/install_mcp2515_overlay.sh
```

检查安装输出和备份路径后，再由操作者决定是否重启。重启前回退命令：

```bash
sudo bash /home/cat/work/robot-can-gateway/rollback_mcp2515_overlay.sh
```

回退脚本仅在 boot overlay 与隔离工作区的构建产物完全相同时删除它。

### 可选：为 CAN 阶段配置受限免密 sudo

不要给 `cat` 配置 `NOPASSWD: ALL`。如果希望免密执行受限操作，同步后用 `sudo visudo -f /etc/sudoers.d/robot-can0` 编辑规则，将 `/home/cat/work/robot-can-gateway/robot-can0.sudoers` 的内容粘贴进去并保存；随后运行 `sudo visudo -c` 确认整份规则加载成功。保存由 `visudo` 校验。

规则只允许 `systemctl reboot`、移除本项目唯一 overlay 文件，以及三条参数固定的 `can0` down / 500000 bitrate / up 命令；不允许任意 root shell、其他接口配置、发送 CAN 帧或修改 sudoers。其他 root 操作仍需密码。

## 运行时标定（CAN v5）

固件把舵机中位/限位/每度脉宽、云台角度范围、轮径/减速比/编码器线数/轴距/轮距做成运行时标定表；上位机通过 ROS 参数和 `/calibration/command` 服务读写，MCU 写入 Flash Sector 7 持久化。同步脚本会把网关和 `robot_calibration.py` 一起复制到板端 `/home/cat/work/robot-can-gateway/`。

### 启动网关与工具

```bash
# 板端
source /opt/ros/jazzy/setup.bash
source /home/cat/work/robot-can-gateway/install/setup.bash
ros2 run robot_can_gateway can_gateway_node --ros-args -p can_interface:=can0

# 另一个终端
source /opt/ros/jazzy/setup.bash
source /home/cat/work/robot-can-gateway/install/setup.bash
TOOL="python3 /home/cat/work/robot-can-gateway/robot_calibration.py"
$TOOL status
$TOOL dump
```

`status` 应显示 `synced=true`。网关启动后逐个 GET 23 个参数；启动时显式 override 的参数在同步后 SET 回 MCU；MCU 复位后自动重新同步。`dump` 输出 23 个参数当前值。

### 标定命令

```bash
$TOOL enter                       # 进入校准会话：锁轮、停阿克曼、转向/云台回中
$TOOL servo steer 1500            # 原始脉宽：tilt|pan|steer，500..2500 us
$TOOL steer -10                   # 按标定表测试前轮角度，返回实际脉宽
$TOOL set steer.center_us 1445    # 单字段设置；先校验，再 SET 到 MCU，失败自动回滚
$TOOL get steer.center_us         # 回读
$TOOL save                        # 保存 23 个参数到 MCU Flash Sector 7
$TOOL exit                        # 退出：转向/云台回中，保持制动
$TOOL defaults --yes              # 恢复 MCU 默认值（不自动保存；会清除主机 override）
```

也可直接使用 ROS 参数/服务：

```bash
ros2 param get /can_gateway steer.center_us
ros2 param set /can_gateway steer.center_us 1445
ros2 service call /calibration/command robot_can_gateway/srv/CalibCommand   "{command: enter, axis: 0, value: 0.0}"
ros2 service call /calibration/command robot_can_gateway/srv/CalibCommand   "{command: servo_pulse, axis: 3, value: 1500.0}"
ros2 service call /calibration/command robot_can_gateway/srv/CalibCommand   "{command: save, axis: 0, value: 0.0}"
```

参数名（23 个，与 MCU 参数 ID 1..23 顺序一致）：`tilt.center_us/min_us/max_us/us_per_deg/min_deg/max_deg`、`pan.*`、`steer.*`、`chassis.wheel_diameter_mm/gear_ratio/encoder_lines/wheelbase_mm/track_width_mm`。`us_per_deg` 带符号，负值表示角度增加时脉宽减小。`center_us/min_us/max_us` 必须是整数微秒；`encoder_lines` 必须是整数；其余为浮点。

### 标定流程（架空车轮、E-stop 或零速）

1. `enter`。先机械对中（断电装舵盘），再用 `servo steer` 以 10–20 µs 步进找直行中位与左右机械限位，留 20–50 µs 余量写 `steer.min_us/max_us`；`center_us` 以目测直行/角度尺 0° 为准，默认 1435 只是起点。
2. 用 `steer 0`、`steer -10`、`steer +10` 核对方向与 `steer.us_per_deg` 符号；用实测最大角度设 `steer.min_deg/max_deg`。`steer_deg` 超出当前 `min_deg/max_deg` 会被拒绝，脉宽还会被 `[min_us,max_us]` 限幅。
3. 云台 `tilt`/`pan` 同样用 `servo` 找中位/限位，设 `us_per_deg` 与 `min_deg/max_deg`。
4. 实测轮径、轴距、轮距、减速比、编码器线数写入 `chassis.*`。
5. `save`；断电/复位后 `status`/`dump` 确认 `CALIB: loaded flash` 与读回值。`defaults --yes` 恢复默认，只有再 `save` 才落盘。
6. `exit`，确认转向/云台回中、后轮保持制动；低速直行/原地转校验里程计与转向方向。

### 安全与限制

- `enter` 前网关检查 `idle_safe`：两轮速度 ≤20 mm/s，且 E-stop 激活/速度命令超时/最后 0x101 为零；不满足返回 `REJECTED_MOVING`。
- 校准会话 800 ms 无活动自动结束；网关每 200 ms 发 `SESSION` 续期。会话期间忽略 `0x101` 运动与 `0x103` 云台；RTT `motor`/`steer` 被拒绝。退出或超时后转向/云台强制回标定中位，后轮保持制动。
- `servo`/`steer` 必须在校准会话内；`set`/`save`/`defaults` 允许会话内或 idle-safe。舵机测试务必架空、小步进；不要用 `servo` 直接撞机械限位。
- `save` 期间 MCU 擦写 Flash 约 1–2 s，CAN 暂停接收，舵机输出暂停；期间到达的 E-stop engage 会在恢复时重新入队锁存。`0x206` 的 SAVE 失败 value 含诊断位（阶段/索引/FLASH_SR/sector error），CLI 会显示 `diag=`。
- 标定值校验只看单字段范围与中位/限位关系，不要求 `max_deg*|us_per_deg|` 落在当前脉宽跨度内；输出始终限幅，转向/云台按限幅后的实际脉宽反算角度。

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

途经点坐标见 `patrol.py` 内 WAYPOINTS 定义。PC 端需安装与当前 ROS 2 环境匹配的 navigation2（Jazzy 环境使用 `ros-jazzy-navigation2`）。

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
source /opt/ros/jazzy/setup.bash
source /home/cat/work/robot-can-gateway/install/setup.bash
ros2 run robot_can_gateway can_gateway_node
```

## 实时优先级授权 (首次部署必做)

`can_gateway_node` 内部调用 `pthread_setschedparam(SCHED_FIFO)` 设置线程实时优先级，
`ekf_node` 通过 launch prefix `chrt -f` 设置。这两个操作都需要 `CAP_SYS_NICE` 权限，
否则会降级为普通 SCHED_OTHER 调度。

```bash
# 每次 colcon build 后需重新执行 (install 目录下的二进制被覆盖)
sudo setcap cap_sys_nice=ep /home/cat/work/robot-can-gateway/install/robot_can_gateway/lib/robot_can_gateway/can_gateway_node
sudo setcap cap_sys_nice=ep /opt/ros/jazzy/lib/robot_localization/ekf_node

# 验证
getcap /home/cat/work/robot-can-gateway/install/robot_can_gateway/lib/robot_can_gateway/can_gateway_node
# 应输出: /home/cat/work/robot-can-gateway/install/robot_can_gateway/lib/robot_can_gateway/can_gateway_node cap_sys_nice=ep

getcap /opt/ros/jazzy/lib/robot_localization/ekf_node
# 应输出: /opt/ros/jazzy/lib/robot_localization/ekf_node cap_sys_nice=ep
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
# 看原始里程计
ros2 topic echo /odom_raw --no-arr

# 看 IMU
ros2 topic echo /imu --no-arr

# 看诊断 (帧率/心跳/滴答)
ros2 topic echo /diagnostics --once

# 看 CAN 原始帧
candump can0

# 仅在电机驱动断开时发送零速、valid 命令示例：
# 0x101 DLC=6: velocity_mm_s=0, omega_mrad_s=0, sequence=0, flags=CMD_FLAG_VALID(0x01)
cansend can0 101#000000000001

# /cmd_vel 应通过 robot_can_gateway 发布；任何非零运动测试须另行确认驱动安全状态。
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.0}}" --once

# CAN 接口状态
ip -details link show can0
```

## 编译 (RK3588)

```bash
cd /home/cat/work/robot-can-gateway
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to robot_can_gateway
source /home/cat/work/robot-can-gateway/install/setup.bash
```

## 常用 topic 检查

```bash
ros2 topic list                    # 所有话题
ros2 topic hz /odom_raw            # /odom_raw 发布频率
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
ros2 topic echo /odom_raw --once | grep "position:" | grep "x:"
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

## Astra Pro 相机 (RK3588)

Astra Pro 深度走 OpenNI2，彩色走 UVC，需两个驱动分开跑。

```bash
# 深度 (OpenNI2, 640x480@30Hz)
ros2 launch astra_camera astra.launch.xml enable_color:=false enable_ir:=false &

# 彩色 (UVC, 640x480@30Hz, YUYV)
ros2 run v4l2_camera v4l2_camera_node --ros-args \
  -p video_device:="/dev/video41" \
  -p pixel_format:="YUYV" \
  -p image_size:="[640,480]" &
```

### 调试

```bash
# 查看 Astra Pro USB 设备
lsusb | grep -i orbbec        # 2bc5:0401 (深度) + 2bc5:0501 (彩色)
# 或
cat /sys/bus/usb/devices/*/idVendor | sort -u | grep 2bc5

# 查找彩色 UVC 设备
v4l2-ctl --list-devices | grep -A2 "Astra"

# 查看 topic
ros2 topic list | grep -E "color|depth|image"
ros2 topic hz /depth/image_raw    # 深度 ~30Hz
ros2 topic hz /image_raw                 # 彩色 ~30Hz

# 看一帧
ros2 topic echo /depth/image_raw --qos-reliability reliable --once
ros2 topic echo /image_raw --qos-reliability reliable --once

# 检查厂商标定
ros2 topic echo /camera/depth/camera_info --once | grep -E "k:|d:"
```

### 已知问题

- **IR/Color 互斥**: Astra Pro 的 IR 和 Color 共用一个传感器，不能同时开。关 IR 才能出 Color。
- **MJPG 不支持**: v4l2_camera 的 MJPG 解码有问题，必须用 YUYV 格式。
- **需两个驱动**: 深度走 OpenNI2 (astra_camera)，彩色走 UVC (v4l2_camera)，不能一个节点搞定。

## RPLIDAR A1 (RK3588)

**驱动**: SLAMTEC 官方 SDK `robot_rplidar` (v2.1.0)，非 apt 的 `rplidar_ros`。
Sensitivity 模式 + angle_compensate + HQ scan + CRC32 校验。

```bash
# 确认串口
ls /dev/ttyUSB0

# 单跑验证
ros2 run robot_rplidar rplidar_node --ros-args \
  -p serial_port:="/dev/ttyUSB0" \
  -p serial_baudrate:=115200 \
  -p frame_id:="laser" \
  -p angle_compensate:=true \
  -p scan_mode:="Sensitivity" \
  -p scan_frequency:=10.0

# 验证
ros2 topic hz /scan    # ~8.6Hz
ros2 topic echo /scan --no-arr --once | grep frame_id  # 应为 'laser'
```

> frame_id `laser`，与 URDF link 名一致。内核需开启 `CONFIG_USB_SERIAL_CH341=y`。
> 旧 apt 驱动 (`rplidar_ros`) 已废弃，建图质量差是**驱动问题**。

## TF 调试 (RK3588)

```bash
# 验证 TF 树: map → odom → base_footprint → base_link → laser/camera/imu
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo odom laser
```

## Gazebo 仿真 (PC)

### 依赖

```bash
sudo apt install ros-jazzy-nav2-bringup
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
