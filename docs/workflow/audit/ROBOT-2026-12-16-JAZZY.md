# 审计：ROS 2 Jazzy / SLAM-Nav2 / 相机迁移

- 日期：2026-12-16（Asia/Shanghai）；2026-12-17 补充 RPP 导航、SLAM、碰撞停止、板端相机/IMU bring-up、RK3588 目标平台构建/RKNN/Astra 与 E-stop v6 结论
- 状态：进行中；VMware Jazzy/Harmonic/Nav2 headless 仿真已完成 open/obstacle 目标、StopZone 停止、SLAM 建图保存/重载 + AMCL 导航；板端 IMX415 cam0 与 MPU6050 已枚举并跑通 ROS Image/CameraInfo/Imu 数据链；RK3588/aarch64 Jazzy 全工作区 9 包构建通过，RKNN 检测器在 NPU 实测推理，Astra 驱动用官方 SDK 构建/加载但无设备；GUI/RViz 交互、离线稳像、标定、Astra 设备与真车阶段未完成。
- 父任务：`ROBOT-2026-12-16-JAZZY`；任务书见 `docs/workflow/tasks/ROBOT-2026-12-16-jazzy-navigation-camera.md`。

## 开工冻结基线

- HEAD：`fe16cc2ceb9b8cb582f58042179e8317e893d511`；branch `main...origin/main`。
- 当时未提交的既有修改：
  - `app/src/robot_bringup/CMakeLists.txt`
  - `app/src/robot_bringup/config/behavior_tree/navigate_simple.xml`
  - `app/src/robot_bringup/config/ekf.yaml`
  - `app/src/robot_bringup/config/nav2_params.yaml`
  - `app/src/robot_bringup/launch/base.launch.py`
  - `app/src/robot_bringup/urdf/robot.xacro`
  - `app/src/robot_sim/CMakeLists.txt`
  - `app/src/robot_sim/launch/simulation.launch.py`
  - `app/src/robot_sim/urdf/robot.gazebo`
  - `app/src/robot_sim/urdf/robot.xacro`
  - `app/src/robot_sim/urdf/robot_sim.xacro`
- 当时未跟踪：`app/src/robot_ydlidar/`、`app/urdf/`、`targets/lubancat-5/board.png`。
- 本轮已读取并留在工作树中的所有 bringup/sim tracked diff；基线修改有真实 Ackermann 几何/导航配置和 Gazebo Classic 插件改写，必须逐项集成，不能以“未提交”删除。YDLIDAR 与 app/urdf 也属已有用户工作。

## 当前审计结论

- 统一模型包 `robot_description` 已创建，bringup/sim 使用其安装 share；`app/urdf/` 留作参考。Xacro 可展开，ROS Jazzy x86_64 构建的五个目标包通过。
- 默认传感器为 YDLIDAR X2；`robot_rplidar` 源码包已删除；Astra 保留为显式可选路径并受真实 SDK 限制。
- Docker Jazzy + Gazebo Harmonic + `ros_gz`、Ackermann、传感器桥、EKF、Nav2/AMCL 集成已实际启动。VMware GUI 中 Gazebo 8.15.0 场景打开、机器人 spawn 成功；地图 server 加载 157×157、0.05 m/格地图，定位和导航 lifecycle manager active，`odom -> base_footprint` TF 可用。一次 `(0.5, 0.0)` 目标的 controller/BT 报成功，最终 odom x≈0.157 m、速度近零；因 xy 容差 0.35 m，该结果不代表目标精度。
- 主验证地图为短时 SLAM 测试生成，未知区域占多数；未验收覆盖/回环。另以 world SDF 几何生成 201×201 oracle map，NavFn 为 (3.0,1.5) 绕过 cylinder 生成 117 个 poses，路径中心线距障碍中心最近 0.615 m；Nav2 执行未完成，一次停在 x≈1.63 m，重试到 x≈2.04 m、3 次 recovery 后仍剩约 1.71 m 并取消。采样 `/cmd_vel_nav` 约 0.015 m/s，`/cmd_vel` 约 0.002 m/s；根因尚未定位。障碍绕行仍未验收，碰撞停止未测。软件渲染下 `/scan` 约 3.7–4.2 Hz、容器峰值约 8 核 CPU，性能门未过。
- 2026-12-17 更新：`/sim/imu` 无数据根因是 world 缺少 `gz-sim-imu-system`（已加，97–100 Hz）；MPPI 0.04 m/s 停滞在离线副本复现为固定噪声 + 非对称加速度裁剪（`ax_min=-0.8/ax_max=0.5`）+ 平坦 softmax 的固定点，非传感器/桥/EKF/执行器故障。控制器改为 RPP（`use_rotate_to_heading=false`、`allow_reversing=false`、`desired_linear_vel=0.18`），Smac Hybrid-A* DUBIN 保留；全局规划半径 0.30 m/局部控制半径 0.20 m 提供纯追踪切弯余量；目标容差 0.12 m/0.30 rad。headless oracle map：`open_short` SUCCEEDED（odom 0.116 m、AMCL 0.113 m、yaw 0.011）；`obstacle_route` SUCCEEDED（odom 0.062 m、AMCL 0.136 m、yaw 0.151），RPP collision 0 次。StopZone 在 base 距墙 0.326 m 触发 STOP，`/cmd_vel` 归零，触发后位移 7 mm。SLAM 20.1 m 路径：158×158@0.05 m、unknown 0.7%、墙/圆柱/方块完整（`slam_map.png`）；地图保存后重载 + AMCL + 两目标 SUCCEEDED（odom 0.115/0.085 m，AMCL 0.165/0.131 m）。残留：回环闭合未单独证明；AMCL 0.1 m 更新步长使停车后 AMCL 误差可略超 0.12 m；仅 headless，GUI/RViz 未复验；仿真地图非产品地图。证据：`docs/workflow/evidence/2026-12-17/jazzy-rpp-nav.md`。
- 板端（2026-12-17，用户授权）：当前 DTB 备份后静态合并 i2c3-m0 + cam0 imx415-1080p60 + mpu6050 overlay 并重启。`imx415 1-001a` 枚举，`/dev/media0,1`、`/dev/video0..19`、`/dev/video11=rkisp_mainpath` 流式；GStreamer 1280×720 NV12 取帧成功。I2C3 0x68 由 `mpu6500_acc/mpu6500_gyro` 绑定（需 modprobe；已装 modules-load 与 udev 规则），100 Hz 原始数据与 gyro 零偏可读。新增 `app/src/robot_camera`：`/image_raw` rgb8 ~40 fps、`/camera_info`、`/imu` 100 Hz；5.29 s bag 211 图/211 CameraInfo/530 IMU。残留：内参/外参/轴向映射未标定（K 占位、axis_rotation 单位阵），仅软件时间戳，离线稳像未评估，未纳入默认 bringup；旧 `eis-live.service` 已停以释放 `/dev/video11`。证据：`docs/workflow/evidence/2026-12-17/lubancat-camera-imu-bringup.md`。
- 2026-12-17 第二轮（C++ 相机链）：Python 节点替换为 C++ `app/src/robot_camera`：V4L2 multi-planar + `/dev/dma_heap/cma` DMABUF 导入（`V4L2_MEMORY_DMABUF`，`VIDIOC_EXPBUF` 不支持但 import 正常）→ RGA `imcvtcolor` NV12→RGB888；RGB888 wstride 必须为像素数。实测 30 fps 发布（CPU≈13% 单核）/60 fps（≈21%）；帧时间戳为内核 V4L2 `CLOCK_MONOTONIC` SOF 时间戳（dt 16.66 ms，比 DQ 早约 17 ms），节点转换为系统时间。IMU 驱动 `sensor-dev` 把 poll_delay_ms 固定为 30 ms，rate=14(10 ms) 实测 accel 73 Hz/gyro 13 Hz，rate=8(4 ms) 约 100 Hz，节点用 `poll_delay_ms=4`。`/camera/imu_sync` 与 `/image_raw` 同频、同 stamp（240/240、150/150；60 fps 稳态 0 miss）。标定工具自检：内参焦距误差 0.53%（RMS 0.113 px）、IMU 静态噪声 0.1 dps、合成相机-IMU bag 时间偏移 11.0 vs 11.5 ms、旋转 0.53°；操作手册 `docs/hardware/CAMERA-IMU-CALIBRATION.md`。残留：实机内参/外参/轴向标定待用户按手册执行；软件时间戳非硬件触发；ISP/3A 模式切换与内核驱动重构未做；防抖未实现。
- 2026-12-17 优化轮：默认 headless（`gui:=false rviz:=false`）；物理步长 1→2 ms（仅机器人 RTF 0.745→0.995）；Nav2 composition 后全 Nav2 RTF 0.43–0.49→0.861–0.971；AMCL 调优后最终误差 0.111/0.109 m；默认 launch 建图 20.11 m，图含 5 条非相邻回环约束，回环闭合已单独证明。证据 `docs/workflow/evidence/2026-12-17/jazzy-rpp-nav.md` §7。GUI/RViz 交互与软件渲染实时率仍未复测。

## 问题与剩余验收

| ID | 等级 | 范围 | 当前证据/限制 | 下一步 |
|---|---|---|---|---|
| JZ-01 | 高 | ROS 目标平台 | 2026-12-17：板端 `/home/cat/work/robot-jazzy` Jazzy/aarch64 全 9 包构建通过（含 astra_camera/robot_ai）；RKNN `librknnrt` 2.3.0 + NPU 驱动 v0.9.8 实测 `640x640, 9 outputs, quant=0`、42–43 ms/帧；Astra 用官方 OpenNI2 SDK 2.3.0.86 arm64 构建并加载厂商库，`list_devices_node` 枚举 0（无相机）；Jazzy API 修复见证据 | Astra 接入硬件后验收设备/图像/深度；真车导航与相机标定仍待安全门 |
| JZ-02 | 中 | SLAM 地图质量 | 2026-12-17 优化轮：默认 headless 建图 20.11 m 闭环，158×158@0.05 m，unknown 0.47%；slam_toolbox 图 44 节点/48 边含 5 条非相邻回环约束 (1,35)(1,36)(2,37)(2,38)(2,39)，`serialize_map` rc 0；地图仅代表仿真世界 | 在真实场地做覆盖/回环评估并保存产品地图 |
| JZ-03 | 中 | Nav2 避障/停止 | 2026-12-17 优化轮：RPP + Smac DUBIN；AMCL `update_min_d/a=0.05`、`alpha=0.05`、目标容差 0.10 m/0.25 rad；oracle map `open_short` odom 0.094/AMCL 0.111/yaw 0.006、`obstacle_route` odom 0.060/AMCL 0.109/yaw 0.035，均 SUCCEEDED；0 RPP collision/missed-rate；StopZone 触发后 7 mm；全 Nav2 headless RTF 0.861–0.971（2 ms 步长 + composition） | AMCL 参数需按真车重调后复验 |
| JZ-04 | 中 | VMware 图形性能 | 默认 headless（gui/rviz 关闭）；2 ms 物理步长 + Nav2 composition 后全 Nav2 RTF 0.861–0.971、scan 8.6–9.7 Hz；GUI 软件渲染未复测，GUI/RViz 交互未验证 | 需要桌面观察时显式 `gui:=true rviz:=true` 复验 |
| JZ-05 | 高 | 运动工具/真车 | ROS lease 源码与单测存在；仅 best-effort，不是硬件截止；2026-12-17 E-stop v6（只锁驱动电机，云台/转向可控，`0x106` + `/steer_cmd`）已实现，固件/网关构建与协议测试通过，未烧录/未实车验证 | 既有安全门关闭后由用户按手册执行烧录、架空 E-stop 转向/云台验证与实车测试 |
| JZ-06 | 中 | 相机/MPU6050 | 2026-12-17：DT/驱动/设备/原始数据/C++ V4L2 DMABUF+RGA 数据链已通（IMX415 1080p60 cam0，30/60 fps；MPU6050 I2C3 0x68，100 Hz；/camera/imu_sync 同 stamp）；标定工具与操作手册完成但实机内参/外参/轴向未标定，仅软件时间戳，防抖未实现 | 用户按 `docs/hardware/CAMERA-IMU-CALIBRATION.md` 实操标定 → 验证 → 离线/实时防抖 |
| JZ-07 | 低 | 运行器 Xauthority | 当前 Mutter Xwayland cookie 已验证；run.sh 自动选择含当前 display cookie 的可读文件 | `bash -n` 通过；隔离 Docker/Xauthority stub preflight 证明选择 Mutter 候选、只读 auth mount、保留 `--network none` 与非 root 用户 |
| JZ-08 | 中 | E-stop 语义 | 2026-12-17 用户明确 E-stop 允许云台/转向转动、驱动电机仍需停止；CAN v6 `0x106` + `/steer_cmd` 已实现，固件/网关构建与协议测试通过；`vcan_test` 回环捕获 86 帧 10.00° `0x106`、40.00° 被拒绝；未烧录/未实车验证 | 用户烧录固件后在架空/断动力条件下验证 E-stop 下转向/云台、驱动锁存与解除路径 |

## 后续补充

- 2026-12-17 目标平台验收：板端 Jazzy 全 9 包构建通过；`robot_ai`/`robot_can_gateway` 功能测试通过（gateway 6 项既有 lint 失败不属功能回归）。RKNN 从 RKNN Model Zoo 优化 ONNX 重新导出 `target_platform=rk3588` FP16 模型（9 输出），板端 NPU 推理约 42–43 ms/帧；`tools/npu/convert_yolov8_to_rknn.py` 增加 9 输出契约校验并拒绝 Ultralytics 默认单输出 ONNX。Astra 驱动用 Orbbec 官方 OpenNI2 SDK 2.3.0.86 arm64 构建通过并加载厂商库，但板端无相机（`lsusb` 无 `0x2bc5`），枚举 0，设备链路未验收。Jazzy API 修复：cv_bridge/image_geometry `.hpp`、`OnSetParametersCallbackType`、`<cstdint>`、`OPENNI2_ROOT` 查找、`robot_ai` 相对模型路径解析。证据 `docs/workflow/evidence/2026-12-17/target-jazzy-rknn-astra.md`、`board-colcon-build-full.log`、`board-rknn-detector.log`、`board-astra-list-devices.log`。
- 2026-12-17 E-stop 语义：用户明确 E-stop 期间云台/转向允许转动、驱动电机仍需停止。已实现 CAN v6 `0x106` 与 `/steer_cmd`，固件 E-stop 只停驱动（`ackermann_stop_drive()`），云台 `0x103` 保持；固件 clean build、网关构建与 `can_protocol`/`motion_test_lease` 2/2 通过，`vcan_test` 回环捕获 86 帧 10.00° `0x106`、40.00° 被拒绝；未烧录/未实车验证。证据 `docs/workflow/evidence/2026-12-17/estop-steer-gimbal.md`。
- 运行证据见 `docs/workflow/evidence/2026-12-16/jazzy-harmonic-nav-smoke.md`；本审计仍在进行中。
- 不把构建或单次 Nav2 action 当作 SLAM/避障/目标精度整体验收。
- 真实硬件工作严格保留用户操作门；板端接线/内核来源缺失时不推进设备树、I2C 或运动操作。

