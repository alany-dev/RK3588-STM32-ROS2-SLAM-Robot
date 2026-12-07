# ROS2 Jazzy 迁移说明

本项目已从 **ROS2 Humble + Gazebo Classic** 迁移到 **ROS2 Jazzy + Gazebo Harmonic**，
并通过 Docker 容器隔离运行环境，不影响宿主已安装的 Humble。

---

## 1. 为什么用容器

| 原因 | 说明 |
|------|------|
| 版本隔离 | 宿主保留 Humble，容器内跑 Jazzy，互不干扰 |
| 环境可复现 | 换机器只需 `docker build` + `docker run` |
| 依赖不污染 | Nav2 / Gazebo / SLAM 的 199 个 apt 包不装进宿主 |

**关键隔离手段**：容器内 `ROS_DOMAIN_ID=42`，宿主 Humble 默认是 `0`。
两者即使同时运行也不会串话题。

---

## 2. 快速开始

```bash
# 1. 构建镜像（首次约 15-25 分钟，取决于网速）
./docker/build.sh

# 2. 进入容器
./docker/run.sh

# 3. 容器内编译
cd /workspace
colcon build --symlink-install --packages-skip robot_ai

# 4. 启动仿真
source install/setup.bash
ros2 launch robot_sim simulation.launch.py
```

`robot_ai` 必须跳过：它依赖 `rknnrt`（RK3588 NPU 的 ARM 库），x86 上无法安装。

---

## 3. 镜像源选择（重要）

国内网络下，**官方 `ros:jazzy` 镜像不可用** —— 最大的层反复 `short read` 或限速到几十 B/s。

实测数据（容器内）：

| 源 | 速度 | 结论 |
|---|---|---|
| `archive.ubuntu.com` | 809 kB/s | 可用，作为 Ubuntu 包源 |
| `mirrors.ustc.edu.cn/ros2` | 65 kB/s | 可用，作为 ROS 包源 |
| `packages.ros.org` | 677 B/s | 太慢 |
| `docker.1panel.live/library/ros:jazzy` | 卡死 | 不可用 |

因此 `Dockerfile.jazzy` 采用 **`ubuntu:noble` 打底 + apt 安装 ROS2** 的方案，
而不是 `FROM ros:jazzy`。

---

## 4. 硬件模型变更

### 底盘：差速 → 阿克曼

| 参数 | 旧（差速） | 新（阿克曼） |
|------|-----------|-------------|
| 轴距 wheelbase | — | 0.176 m |
| 轮距 track | 0.275 m | 0.1664 m（后轮） |
| 轮半径 | 0.0323 m | 0.0375 m |
| 转向 | 左右轮差速 | 前轮转向，最大 1.222 rad（70°） |
| 驱动 | 四轮 | 后轮 |

### 传感器布局

```
        ┌─────────────────┐
        │  2-DOF 云台      │  上层平台 z=0.0847
        │  + 相机          │
        │  + 相机 IMU      │  (400Hz, 低噪声, 防抖用)
        └─────────────────┘
        ┌─────────────────┐
        │  上层平台        │  z=0.0822
        └─────────────────┘
        ┌─────────────────┐
        │  2D 激光雷达     │  底层平台 z=0.0347
        │  + 底盘 IMU      │  (200Hz)
        │  底层平台        │
        └─────────────────┘
```

URDF 关键改动：
- `laser_joint`：从上层移到**底层平台顶面**，扫描平面避开上层遮挡
- `imu_joint`：从底盘内部移到**底层平台顶面**
- `gimbal_mount_joint`：固定在上层平台顶面
- 新增 `gimbal_base_link` → `gimbal_yaw_link` → `gimbal_pitch_link` → `mix415_camera_link` → `mix415_optical_frame` 链条

---

## 5. 实机 / 仿真分离

| 文件 | 用途 | 是否进实机 |
|------|------|-----------|
| `robot_bringup/urdf/robot.xacro` | 硬件模型（几何、惯量、TF） | ✅ |
| `robot_sim/urdf/robot.xacro` | 同一份文件的副本（symlink 亦可） | ❌ |
| `robot_sim/urdf/robot.gazebo` | Gazebo 插件与传感器 | ❌ |
| `robot_sim/urdf/robot_sim.xacro` | 仿真入口（include 上面两个） | ❌ |

**两份 `robot.xacro` 必须保持一致** —— 实机和仿真用同一套 link/joint 名，
否则 TF 对不上。修改后建议：

```bash
cp app/src/robot_bringup/urdf/robot.xacro app/src/robot_sim/urdf/robot.xacro
```

---

## 6. 仿真链路

```
gz sim (Harmonic)
   ├─ AckermannSteering 插件  →  /cmd_vel 进，/odom 出
   ├─ gpu_lidar              →  /scan
   ├─ imu (底盘)             →  /imu
   ├─ imu (相机)             →  /camera_imu
   ├─ camera                 →  /camera/image_raw
   └─ JointPositionController→  /gimbal/yaw_cmd, /gimbal/pitch_cmd
          │
   ros_gz_bridge (gz_bridge.yaml)
          │
   ROS2 话题
          │
   robot_state_publisher  →  TF
   slam_toolbox           →  map→odom + /map
```

### 云台控制

```bash
# 偏航到 0.5 rad（左转约 29°）
ros2 topic pub --once /gimbal/yaw_angle std_msgs/msg/Float64 "{data: 0.5}"

# 俯仰到 -0.3 rad（低头约 17°）
ros2 topic pub --once /gimbal/pitch_angle std_msgs/msg/Float64 "{data: -0.3}"
```

`gimbal_cmd_node` 会做限幅（yaw ±π，pitch -0.785~0.524）和斜率限制（默认 1.5 rad/s），
再转发到 `/gimbal/yaw_cmd` / `/gimbal/pitch_cmd` 供 Gazebo 消费。

---

## 7. 已知限制

### 阿克曼无法原地转向

差速底盘可以 `v=0, w≠0` 原地旋转，阿克曼不行 —— 轮子不转就没有偏航。
Nav2 的 DWB 默认会下发纯旋转指令，因此 `nav2_params.yaml` 里：

```yaml
min_vel_x: 0.0    # 禁止纯旋转（原来是 -0.25 允许倒车）
```

如果场景需要倒车，需改用支持倒车的控制器（如 `RegulatedPurePursuit`）。

### CAN 协议缺转向字段

STM32 固件（`stm32/prj/Core/Src/can_protocol.c`）目前只处理 `0x101` 四路电机速度，
**没有转向指令**。

本次在 `robot_can_gateway` 侧新增了 `0x104` 帧（int16 转向角，单位 mrad），
但 **STM32 侧尚未实现**。当前状态：

- 仿真：完整阿克曼（Gazebo 插件驱动转向关节）
- 实机：`0x104` 帧被 STM32 忽略，前轮不转，等同于只驱动后轮

要让实机跑阿克曼，需要在 STM32 增加：
1. `can_protocol.c` 里处理 `0x104`，解析 int16 mrad
2. 一路 PWM 输出驱动转向舵机（TIM1 四通道已被电机占用，需另找定时器）
3. 舵机角度闭环（若用数字舵机则可开环）

---

## 8. 容器使用注意事项

### 进程残留

`run.sh` 每次启动前会 `docker rm -f` 同名容器，且用 `--rm` 保证退出即删。
如果容器异常退出残留：

```bash
docker ps -a | grep robot-jazzy
docker rm -f robot-jazzy
```

### 话题残留

如果发现容器内看到宿主 Humble 的话题（或反之），检查 `ROS_DOMAIN_ID`：

```bash
# 容器内
echo $ROS_DOMAIN_ID    # 应为 42

# 宿主
echo $ROS_DOMAIN_ID    # 应为空或 0
```

### 图形界面

`run.sh` 会：
1. `xhost +SI:localuser:$USER` 临时授权
2. 生成独立 XAUTHORITY 临时文件（不碰宿主 `~/.Xauthority`）
3. 退出时自动撤销授权并删除临时文件

如果 RViz/Gazebo 黑屏，先确认宿主能显示：

```bash
echo $DISPLAY          # 应类似 :0
xdpyinfo | head -3     # 应能输出
```

Wayland 会话下 `DISPLAY` 可能为空，此时 `run.sh` 默认用 `:0`。

---

## 9. 与 Humble 版本的差异清单

| 项目 | Humble | Jazzy |
|------|--------|-------|
| 仿真器 | Gazebo Classic 11 | Gazebo Harmonic (gz-sim8) |
| 仿真启动 | `gazebo_ros/launch/gazebo.launch.py` | `ros_gz_sim/launch/gz_sim.launch.py` |
| 模型注入 | `spawn_entity.py` | `ros_gz_sim create` |
| 话题桥接 | 无需（插件直接发 ROS 话题） | 需要 `ros_gz_bridge` |
| 传感器定义 | `<gazebo reference>` + `libgazebo_ros_*.so` | `<gazebo reference>` + gz-sim system 插件 |
| 底盘插件 | `libgazebo_ros_diff_drive.so` | `gz-sim-ackermann-steering-system` |
| 时钟 | 自动 | 必须桥接 `/clock` |
