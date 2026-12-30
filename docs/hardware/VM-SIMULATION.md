# VMware 上的 Jazzy / Gazebo Harmonic 仿真

使用仓库自带的 Docker 镜像运行 ROS 2 Jazzy、Gazebo Harmonic、`ros_gz`、Nav2 与 slam_toolbox。默认 headless（`gz sim -s`，不启动 Gazebo GUI/RViz，不需要 X11）；需要桌面观察时显式传 `gui:=true rviz:=true`。容器只跑隔离仿真，不映射 CAN、USB、串口、摄像头或其他物理设备。

## 环境要求

- 默认 headless 模式只需要 Docker，不需要 X11；要打开 Gazebo GUI/RViz 才需要 VMware Ubuntu 22.04 x86_64 图形会话（`DISPLAY=:0`、`xauth`、`/tmp/.X11-unix/X0`）。运行器先检查 `$XAUTHORITY` 与 `~/.Xauthority` 是否含当前 display cookie，再查找 Mutter Xwayland cookie 文件。
- 2026-12-17 优化后 headless 实测（8 核 VMware，`gui:=false rviz:=false`，物理步长 2 ms，Nav2 composition）：全 Nav2 运行 RTF 约 0.85–0.97，`/scan` 8.6–9.7 Hz、`/sim/imu` 86–97 Hz、`/odom` 43–49 Hz；仅机器人+传感器时 RTF≈0.995。GUI 软件渲染此前 `/scan` 约 3.7–4.2 Hz、容器峰值约 8 核，本轮未复测 GUI。
- 镜像以 ROS 官方 Jazzy 基础镜像 digest 构建，软件包由 ROS/Ubuntu apt 仓库解析。若 ROS 仓库签名密钥过期，构建应失败；更新基础镜像 digest 后重建，不要禁用 apt 签名验证。

## 构建和打开容器

在仓库根目录：

```bash
bash app/docker/build.sh
bash app/docker/run.sh
```

`run.sh` 打印带 `org.robot-jazzy-sim.managed=true` 标签的本次容器名，再打开普通用户 shell。`app/` 挂载到容器 `/workspace`。容器使用 `--network none`，只读挂载 X11 socket 和权限为 0600 的临时 Xauthority，不映射设备、不用特权模式；退出后容器与临时授权文件清理。镜像预装 Jazzy 仿真与导航依赖，因此该工作区构建无需联网；旧的相机/AI 运行时包已删除，仿真不启动 `robot_webrtc_av`（无相机/IMU/音频/NPU 硬件）；需要 WebRTC 桥时显式 `use_webrtc:=true` 且只启动 Data（`use_av` 在仿真里必须为 `false`，设为 `true` 会直接报错）。地图存放在宿主 `app/maps/`（容器 `/workspace/maps`），不会随临时容器删除。

容器 shell 中先构建 ROS 工作区：

```bash
cd /workspace
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to robot_sim --event-handlers console_direct+
source install/setup.bash
```

从 `app/` 作为 Docker build context 可避免把仓库中的大体积 STM32、SDK 和 Git 内容带入构建上下文。

## 运行仿真

默认以 headless 启动 Gazebo Harmonic（`gz sim -s`）、Ackermann 机器人、YDLIDAR X2 模拟扫描、IMU、EKF 和 slam_toolbox（不启动 Gazebo GUI 与 RViz）：

```bash
ros2 launch robot_sim simulation.launch.py
```

关键流为 `/clock`、`/cmd_vel`、`/scan`、`/sim/imu`、`/sim/odom`、`/odom`、`/tf`。`use_sim_time` 在 Gazebo、robot_state_publisher、EKF、SLAM/Nav2 与 RViz 中开启。Gazebo 插件只发仿真 odometry；EKF 输出 ROS `/odom -> base_footprint`，避免与 EKF 重复发布里程计 TF。世界文件加载 `gz-sim-imu-system` 后 `/sim/imu` 才有发布者（实测 97–100 Hz）；缺少该插件时传感器存在于 SDF 但 `/sim/imu` 无消息。

需要桌面观察时显式打开 GUI/RViz（需要 X11）：

```bash
ros2 launch robot_sim simulation.launch.py gui:=true rviz:=true
```

只启动物理场景与桥接，便于接口诊断：

```bash
ros2 launch robot_sim simulation.launch.py slam:=false navigation:=false
```

### 建图与 Nav2 分阶段运行

SLAM 建图与 Nav2 地图定位必须分开。先用默认模式移动仿真车并保存地图：

```bash
ros2 launch robot_sim simulation.launch.py
ros2 run nav2_map_server map_saver_cli -f /workspace/maps/sim_map
```

随后结束这次 launch，再用保存的地图做 Nav2 定位与目标点冒烟测试：

```bash
ros2 launch robot_sim simulation.launch.py slam:=false navigation:=true map:=/workspace/maps/sim_map.yaml
```

在 VMware 的集成运行中，Gazebo 8.15.0 成功生成机器人；`/clock`、`/scan`（frame `laser`）、`/sim/imu`、`/sim/odom`、`/odom` 与 TF 可用；EKF 提供 `odom -> base_footprint`。世界物理步长为 2 ms（`real_time_update_rate=500`），`robot_sim` 的 `empty.world` 已更新；Nav2 通过 `navigation.launch.py` 的 `use_composition:=True` 在 `component_container_isolated` 内运行。

2026-12-17 headless 验证（详见 `docs/workflow/evidence/2026-12-17/jazzy-rpp-nav.md`）：

- 控制器为 Regulated Pure Pursuit（`desired_linear_vel=0.18`、`lookahead_dist=0.40`、`use_rotate_to_heading=false`、`allow_reversing=false`），规划器为 Smac Hybrid-A*（DUBIN，最小转弯半径 0.50 m）。此前 MPPI 在 0.20 m/s 底盘上稳定输出约 0.04 m/s，已在离线副本复现为固定噪声 + 非对称加速度裁剪 + 平坦 softmax 的固定点，非传感器/桥/EKF/执行器问题。
- 全局规划半径 0.30 m（`inflation_radius=0.45`）、局部控制半径 0.20 m（`inflation_radius=0.30`）：0.10 m 余量避免纯追踪切弯触发 RPP 的 footprint 碰撞检查；目标容差 0.10 m / 0.25 rad；AMCL `update_min_d/a=0.05`、`alpha1..4=0.05`（仿真低噪声里程计）。
- oracle map（SDF 几何构造，非产品地图）：`open_short`（1.0,0）与 `obstacle_route`（3.0,1.5，绕过圆柱）均 SUCCEEDED；odom 误差 0.094 m / 0.060 m，AMCL 误差 0.111 m / 0.109 m，yaw 误差 0.006 / 0.035 rad；无 RPP collision 中止。
- collision_monitor StopZone：机器人从 x=3.0 以 0.08 m/s 驶向东墙，base 距墙 0.326 m 时触发 STOP，`/cmd_vel` 归零，触发后位移 7 mm。
- SLAM：`slam:=true` headless，固定 6 路点闭环 20.1 m；地图 158×158@0.05 m，origin (−3.954,−3.954)，occupied 961 / free 23 829 / unknown 174（0.7%），四面墙、圆柱与方块完整（`docs/workflow/evidence/2026-12-17/slam_map.png`）；保存后 `slam:=false navigation:=true map:=<saved>` 重载 + AMCL：两个目标 SUCCEEDED（odom 0.115/0.085 m，AMCL 0.165/0.131 m）。
- 回环闭合：见 `docs/workflow/evidence/2026-12-17/jazzy-rpp-nav.md` 第 7 节（slam_toolbox 图约束分析）；仿真地图只代表仿真世界；GUI/RViz 交互与软件渲染下的实时率未复验。Nav2 控制器/最小转弯半径/footprint 仍是暂定几何参数，不是实车测量值。

## 显示与停止

Gazebo GUI 与 RViz 默认关闭（`gui:=false`、`rviz:=false`），需要时显式传 `gui:=true rviz:=true`。GUI 若无法打开，先检查运行用户、`DISPLAY=:0`、Xauthority 和窗口错误；不需要也不应通过 `xhost +` 放宽授权。当前 VMware 图形加速有限，GUI 下实时率低于 headless；优先用默认 headless 模式做导航/建图验收。

容器在前台。退出 shell 或 Ctrl-C 会移除由 `run.sh` 创建的容器。使用其打印出的容器名查看日志或安全停止：

```bash
bash app/docker/inspect.sh robot-jazzy-sim-<本次输出的唯一后缀>
bash app/docker/stop.sh robot-jazzy-sim-<本次输出的唯一后缀>
```
