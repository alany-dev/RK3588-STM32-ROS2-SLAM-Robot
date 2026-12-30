# Tools — PC ↔ RK3588 常用命令速查

## 部署代码到 RK3588

```bash
# 本机仓库根目录运行：只同步 CAN gateway 与 MCP2515 overlay 到板端隔离目录，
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

## 部署 robot_webrtc 到 RK3588（同步代码脚本）

代码在本机编写，板端只做同步后的编译、测试和验收；模型训练等 GPU 工作见[开发、板端验证与 GPU 训练环境](../docs/development/DEVELOPMENT-ENVIRONMENTS.md)。**所有板端代码同步都必须走 `tools/sync_code_to_board.sh`（或同等的 rsync）**，不要逐个文件 scp/base64 上传。脚本用 rsync 把 `app/src/robot_webrtc/`、`web/`（控制台页面）和 `tools/webrtc/`（验收驱动、夹具、结果与基准工具）同步到板端隔离工作区，默认 `/home/cat/work/robot-webrtc`（可用 `ROBOT_BOARD_WORKSPACE` 覆盖），随后解包音频开发包、用 Jazzy 构建并跑音频/能力 gtest：

```bash
# 本机仓库根目录运行：同步 + 构建 + smoke gtest
ROBOT_WEBRTC_AUDIO_SOAK_SECONDS=600 bash tools/sync_code_to_board.sh

# 只同步代码（不构建、不跑测试；改 web/ 或验收脚本时使用）
bash tools/sync_code_to_board.sh --sync-only
```

设置 `ROBOT_WEBRTC_AUDIO_SOAK_SECONDS=600` 追加 10 分钟真实 ALSA 浸泡（板端喇叭接口损坏，只验证播放流与管线稳定，不做发声验证）。板端工作区用 `.dsh-robot-webrtc-workspace` 标记（v2），拒绝覆盖未标记目录；SSH 使用本机已配置的 `~/.ssh/robot_can_gateway_lubancat_ed25519`（脚本为 `BatchMode=yes`，不接收交互密码；可用 `ROBOT_BOARD_KEY` 覆盖），无需在命令里写密码。板端 libdatachannel 复用 `/home/cat/local`。同步后验收驱动位于板端 `/home/cat/work/robot-webrtc/tools/webrtc/ticketNN/`，共享 CDP 辅助在 `tools/webrtc/common/`。worktree、规格与 Git 元数据不同步；证据需取回本机后才能用于关闭工单。GPU 密钥与命令见[环境约定](../docs/development/DEVELOPMENT-ENVIRONMENTS.md)。

## 运行时标定（CAN v6，兼容 v5 标定帧）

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

# 终端3: SLAM 建图；保存地图后先结束这个 launch
ros2 launch robot_bringup slam.launch.py

# 停止 SLAM 后，用已保存并审核的地图启动定位与导航
ros2 launch robot_bringup navigation.launch.py map:=/absolute/path/to/reviewed-map.yaml

# 终端4：robot_webrtc AV/Data（demo.launch.py 默认已包含；也可单独启动）
ros2 launch robot_webrtc robot_webrtc.launch.py

# 相机/IMU 标定模式（先停运行时 AV；工具与版本化标定见 robot_calibration）
ros2 launch robot_webrtc calibration.launch.py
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

# 取消 /navigate_to_pose 上的所有活动目标（会影响该 action 的全部客户端）
ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{goal_info: {goal_id: {uuid: [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]}, stamp: {sec: 0, nanosec: 0}}}"

# RViz2: Fixed Frame=map, Map Durability=Transient Local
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

## E-stop 与转向/云台（CAN v6）

E-stop（`/emergency_stop` → CAN `0x102`）只锁驱动电机；云台（`0x103`）和转向保持可控。
这是 2026-12-17 用户确认的语义，取代此前“E-stop 是否冻结云台/转向”的未决项。

- 云台：E-stop 期间 `/gimbal_cmd` 仍按 20 Hz 保活并执行，固件不拦截 `0x103`。
- 转向：E-stop 激活时，网关接受 `/steer_cmd`（`std_msgs/Float32`，单位度），以 20 Hz
  发送 CAN `0x106`；固件仅在 E-stop 期间、非标定会话内执行 `ackermann_set_steer`，
  角度限幅为标定表 `steer.min_deg..steer.max_deg`。非 E-stop 时 `/steer_cmd` 被拒绝，
  行驶中的转向仍由 `0x101` 的阿克曼运动学决定。
- E-stop 触发时不再自动回正转向；解除后网关仍以 100 Hz 发送零 `0x101`，固件按既有零速逻辑回正转向。驱动电机在 E-stop 时保持锁存制动，`/cmd_vel` 仍被拒绝。
- 网关在 E-stop 触发/解除时清空 `/steer_cmd` 缓存，下次 E-stop 不会自动套用旧角度。

```bash
# E-stop 激活时，手动把前轮转到 +10°，再回正
ros2 topic pub -r 10 /steer_cmd std_msgs/msg/Float32 "{data: 10.0}"
ros2 topic pub -r 10 /steer_cmd std_msgs/msg/Float32 "{data: 0.0}"
```

**验证边界**：固件 ELF 构建通过，网关 `can_protocol`/`motion_test_lease` 测试通过；
尚未烧录到实车，也未在实车 E-stop 状态下执行转向动作。烧录与架空/断动力条件下的
E-stop 转向/云台复验由用户按安全门执行。证据见
`docs/workflow/evidence/2026-12-17/estop-steer-gimbal.md`。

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

### 轮径与里程计检查

只在 ROBOT-2026-12-14 总供电/实体急停安全门通过后做低速测量。先确认车辆可由实体急停立即停下、封闭场地无人、操作者全程监护；用 `robot_motion_test.py hold` 在 Joy deadman 持续按住时分段做极短直行，单段不超过 2 秒且网关限制 0.05 m/s。每段结束确认静止后读取 `/odom_raw`，与卷尺实测距离比较；不要手动杀网关来“归零”，也不要把短租约视为保证停车。异常立即使用实体急停。

```bash
ros2 topic echo /odom_raw --once
python3 tools/robot_motion_test.py hold --vx 0.03 --wz 0.0 --seconds 1 \
  --deadman-topic /joy --button-index <按住时为1的索引> --odom-topic /odom_raw
```

轮径修正只能应用于有足够样本、明确起终点与速度工况的测量；保存修改前后的参数快照及原始里程计/距离读数。
### 里程计速度协方差（只读采样）

```bash
# 被动采样 /odom 的 twist.twist.linear.x，最多等待 15 秒
bash tools/calib_linear.sh 100 /odom

# 被动采样 twist.twist.angular.z
bash tools/calib_angular.sh 100 /odom
```

两个工具只订阅里程计，不发布 `/cmd_vel`；不足指定样本数时返回失败，不输出协方差。方差使用当前静止/运动状态的总体样本方差，写回配置前须确认数据工况与单位。

### 低速运动测试（ROS 网关软件租约）

仅在完成 ROBOT-2026-12-14 总供电与实体急停安全门后，由操作者在封闭场地、实体急停可及且全程监护时使用；按具体手柄配置查明 `/joy` deadman 按钮索引。工具/网关尽力限制为 0.05 m/s、最多 2 秒、250 ms 心跳租约，松开或手柄/里程计失联时请求零速并锁住网关，重置需单独人工确认。

```bash
source /opt/ros/jazzy/setup.bash
source app/install/setup.bash
python3 tools/robot_motion_test.py hold --vx 0.03 --wz 0.0 --seconds 1 \
  --deadman-topic /joy --button-index <按住时为1的索引> --odom-topic /odom_raw
```

这属于 ROS 进程内的尽力限制，不是硬件安全截止；调度/进程停顿、CAN 写失败或另一个 `/cmd_vel` 发布者可能破坏停止预期。物理急停和现场监护不能由工具替代。发生异常立即使用实体急停；只有车辆确认静止且运动发布者已停止后才运行 `reset` 子命令。

### 陀螺零偏验证 (RK3588)

```bash
# 静止时 gyro z 应 < 0.005 rad/s
ros2 topic echo /imu --no-arr --once | grep -A3 angular_velocity
```

### 历史标定记录 (2026-06-20；未按当前硬件与软件复测)

下表仅供追溯旧工况，不作为当前机器人配置或复验结果。重新使用前须按上文的安全门和有限样本流程重新测量。

| 参数 | 值 | 方法 |
|------|-----|------|
| gyro_bias | STM32 启动 200 帧采样 | 静止 1s, Gz 0.6→<0.2°/s；旧记录 |
| WHEEL_BASE | 0.275m | 卷尺实测 (±3mm)；旧记录 |
| WHEEL_RADIUS | 0.0323m | 旧记录：直线 1m×3 平均；当前未复测 |
| WHEEL_BALANCE | **0.005** | 旧记录：地面打滑目测微调；当前未复测 |
| twist.cov[0] | 0.0226 | 旧记录：0.3m/s 方差；当前未复测 |
| twist.cov[35] | 0.0613 | 旧记录：0.5rad/s 方差；当前未复测 |

> 旧记录曾称 BALANCE=0.003 用轮速差对冲陀螺假旋转信号、陀螺校准后“仅需 0.001”；这是历史说明，尚未用当前底盘和软件复核。

## RKNN YOLO26n-seg / YOLO26n-depth（RK3588）

旧的检测资产已随旧包退役删除。当前工具链与模型见
[`tools/npu/README.md`](npu/README.md) 与 [`tools/npu/yolo26/README.md`](yolo26/README.md)：

- 模型：`tools/npu/yolo26/models/yolo26n-seg-rk3588.rknn`（640 letterbox FP16）、
  `yolo26n-depth-640x480-int8.rknn`（部署默认 640×480 stretch INT8）、
  `yolo26n-depth-rk3588.rknn`（768 stretch FP16 基线）；
- 工具链：RKNN-Toolkit2 / `librknnrt` **2.3.2+（<2.5）**，板端消费方为
  `robot_webrtc_av` 的 `PerceptionStage`（同帧双模型 + 后处理/融合，10 Hz 目标）；
- 部署：`deploy/board/install_release.sh` 把 `models/*.rknn` 装进版本化
  `releases/<version>/models/` 并通过 `current/models` 提供。

## YDLIDAR X2（默认 2D LiDAR）

驱动包 `robot_ydlidar` 默认使用 `params/X2.yaml`，串口默认 `/dev/ttyUSB0`，扫描 frame 为 `laser`。确认设备权限与型号/波特率后启动：

```bash
ls -l /dev/ttyUSB0
ros2 launch robot_ydlidar ydlidar.launch.py

# 验证 scan 发布与坐标 frame
ros2 topic hz /scan
ros2 topic echo /scan --once
ros2 run tf2_ros tf2_echo base_link laser
```

若使用其他串口或经审核的参数文件，可显式传入：

```bash
ros2 launch robot_ydlidar ydlidar.launch.py port:=/dev/ttyUSB1 params_file:=/path/to/X2.yaml
```

## TF 调试 (RK3588)

```bash
# 验证 TF 树: map → odom → base_footprint → base_link → laser/camera/imu
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo odom laser
```

## VMware Gazebo Harmonic 仿真

维护中的 Docker / Jazzy / Gazebo Harmonic 流程、SLAM 建图、地图保存及 Nav2 重载命令见 [`docs/hardware/VM-SIMULATION.md`](../docs/hardware/VM-SIMULATION.md)。地图保存在容器绑定的 `app/maps/`，必须与现场地图区分。当前脚本和参数已经过部分 Jazzy 构建；Gazebo 图形交互、完整话题/TF 闭环、SLAM 地图与障碍导航仍需在 VMware 实际验收。
