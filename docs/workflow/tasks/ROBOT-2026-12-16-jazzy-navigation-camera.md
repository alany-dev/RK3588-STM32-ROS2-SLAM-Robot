# 任务：LubanCat-5 Jazzy 导航与相机集成

## 调度安排
- **速记（一行）**：`S0→S6 | 全量 ROS 包/接口审计 + 目标架构构建 + Docker GUI 仿真 + 受门禁的真车校准/外设 bring-up | 证据锚定每一阶段；真车只由用户操作 | 时间盒：分阶段滚动，当前先完成 S0–S4 软件/仿真基线 | 重排：安全门、目标依赖、GUI 性能或硬件事实不符`
- **入口段**：S0/S1 已完成用户澄清及源码/VM 初查；本轮从 S1-B 建档并继续包审计。
- **覆盖段**：本任务覆盖 ROS 发行版迁移、YDLIDAR X2、统一模型、VMware Docker 仿真、SLAM/Nav2 仿真、真车校准及 IMX415/MPU6050 bring-up；各阶段分别完成 S4/S5 证据后推进。
- **审计深度 / 验证范围**：逐包 manifest/build/launch/config/caller 与跨架构依赖审查；Docker 构建与图形运行；Gazebo-Harmonic 传感器/车辆/Nav2/SLAM 闭环；真实设备门逐层取原始证据。板端写入、重启、烧录及硬件动作由用户执行。
- **时间盒与节奏**：分成可独立验收的子任务；当前先冻结仓库状态并完成源码/环境审计，能构建即早跑构建。板端 SSH 未接入时继续完成所有独立的软件与仿真工作，硬件项保持阻塞而非假定通过。
- **并行 / 组队**：Lead 独占维护共享任务板与决策；ROS 包审计和 VM 环境审计可并行只读。源码实现由 Lead 按互斥范围集成；不并发执行板端操作。
- **记录位置**：本任务书、`docs/workflow/board.md`、`docs/workflow/decisions.md`、`docs/workflow/audit/ROBOT-2026-12-16-JAZZY.md`、`docs/workflow/evidence/2026-12-16/`。
- **重新调度条件**：现有在途 diff 与架构目标冲突；Jazzy/Harmonic 依赖在实际目标平台不成立；VMware GUI 性能影响场景验收；硬件安全门失败；板端 DTS/驱动/恢复证据不完整；需求或验收变化。
- **优先级依据**：先统一模型、时钟、雷达及仿真接口，能使 SLAM/Nav2 与后续真车校准可重复且降低硬件风险；容器/仿真可以先于真实设备访问推进。真实设备导航依赖仿真验收与既有 CAN/总供电安全任务。
- **父任务 / 来源**：根任务；来源为用户请求及已批准实施计划。

## 目的
让 LubanCat-5 V1 真车和 VMware 仿真都使用 ROS 2 Jazzy；以 YDLIDAR X2、Ackermann 底盘和统一模型形成安全可复现的 SLAM/Nav2 闭环，再依据实测校准真车；随后接入 IMX415 + MPU6050 并完成数据链、离线稳像评估及 Linux bring-up 笔记。

## 验收标准（可测）
- [x] `app/src/` 所有 ROS 包均已按 Jazzy 目标依赖和 API 审计；每种实际目标架构有构建/测试结论，RKNN 与 Astra 等架构限制明确，无 stub 冒充目标通过。2026-12-17：板端 `/home/cat/work/robot-jazzy` 的 9 个包（含 `astra_camera`、`robot_ai`）在 Jazzy/aarch64 全量构建通过；`robot_ai` 以 `librknnrt.so` 2.3.0 在 NPU 实测 `640x640, 9 outputs, quant=0`、约 42–43 ms/帧；Astra 用 Orbbec 官方 OpenNI2 SDK 2.3.0.86 arm64 构建通过并加载厂商库，但板端无 Astra 相机，`list_devices_node` 枚举 0 个设备，设备图像/深度链路仍未验收。Jazzy API 修复（cv_bridge/image_geometry 头文件、参数回调类型、cstdint、OPENNI2_ROOT 查找）与证据见 `docs/workflow/evidence/2026-12-17/target-jazzy-rknn-astra.md`。
- [x] `app/src/robot_description/` 是唯一安装的模型来源；bringup/sim 从包 share 读取同一模型，`app/urdf/` 只作参考；VMware 验证 `/scan` frame 与 `odom -> base_footprint` TF。
- [x] 默认传感器启动只包含 YDLIDAR X2；仓库移除 `robot_rplidar` 包；Astra 为显式可选路径且默认关闭。2026-12-17：Astra 驱动已用官方 OpenNI2 SDK 2.3.0.86 arm64 在板端构建并加载厂商库，但板端无相机（枚举 0 个设备），设备路径仍未验收。
- [ ] Jazzy + Gazebo Harmonic + `ros_gz` + Nav2 + slam_toolbox + RViz Docker 环境可重建、可按文档启停；默认 headless（`gui:=false rviz:=false`），Gazebo X11 窗口与隔离容器已验证，RViz/GUI 交互仍未验收；无真实 CAN/USB 设备暴露给仿真容器。
- [x] Ackermann 仿真核心 `/cmd_vel`、`/odom`、TF、`/scan`、IMU、时钟已运行；2026-12-17 更新：world 增加 `gz-sim-imu-system` 后 `/sim/imu` 约 97–100 Hz，EKF 航向跟随 `/sim/odom`。MPPI 0.04 m/s 停滞已在离线副本复现为优化器/加速度裁剪失配，改用 Regulated Pure Pursuit（确定性，无采样）；Smac Hybrid-A*（DUBIN，0.50 m 最小转弯半径）保留。headless + oracle map：`open_short`（1.0,0）成功，odom 误差 0.116 m、AMCL 0.113 m、yaw 0.011 rad；`obstacle_route`（3.0,1.5）成功，odom 误差 0.062 m、AMCL 0.136 m、yaw 0.151 rad；RPP collision 0 次。collision_monitor StopZone 在 base 距墙 0.326 m 触发 STOP，`/cmd_vel` 归零，触发后位移 7 mm。SLAM 20.1 m 闭环路径建图：158×158@0.05 m，unknown 0.7%，墙/圆柱/方块完整（见 `slam_map.png`）；地图保存后重载 + AMCL + 两个目标均 SUCCEEDED（odom 误差 0.115/0.085 m，AMCL 0.165/0.131 m）。2026-12-17 优化轮：默认 `gui:=false rviz:=false`；物理步长 2 ms；Nav2 `use_composition:=True`；全 Nav2 headless RTF 0.861–0.971（scan 8.6–9.7 Hz、IMU 86–97 Hz、odom 43–49 Hz）；AMCL `update_min_d/a=0.05`、`alpha=0.05`、目标容差 0.10 m/0.25 rad，`open_short` odom 0.094/AMCL 0.111/yaw 0.006、`obstacle_route` odom 0.060/AMCL 0.109/yaw 0.035，均 SUCCEEDED；默认 launch 建图 20.11 m，44 节点/48 边含 5 条非相邻回环约束，地图 158×158@0.05 m、unknown 0.47%，`serialize_map` rc 0。残留：GUI/RViz 交互未复验、AMCL 参数需按真车重调、地图仅代表仿真世界。
- [ ] 真车前有可执行校准手册；旧无限期运动脚本不再发布命令；增加只读有限里程计采样及 ROS 网关内最多 2 s、0.05 m/s、250 ms 心跳的 best-effort 运动租约、手柄 deadman 与人工确认，明确这不是硬件截止，并验证异常/中断路径；不开展未经用户操作的真车运动。
- [ ] 真车导航测试仅在仿真通过、`ROBOT-2026-12-14` 相关总供电/急停/零速安全门关闭后开展；用户执行，保存参数快照、各层原始日志、通过/失败及恢复证据。
- [ ] IMX415 + MPU6050 在板端逐层验证 DTS probe、media/V4L2、I2C3/IIO、同步 ROS Image/CameraInfo/Imu 和 frames/time；先离线评估稳像，报告抖动变化、裁切/视场和同步误差。数据验收后 cam0 才纳入默认整机启动；Astra 仍保持关闭。2026-12-17 进展：板端 DTB 已合并 i2c3-m0 + cam0 imx415-1080p60 + mpu6050 overlay 并重启；`imx415 1-001a` 枚举、`/dev/media0,1`、`/dev/video0..19`、`/dev/video11=rkisp_mainpath` 流式工作；I2C3 0x68 由 `mpu6500_acc/mpu6500_gyro` 绑定，`/dev/gyrosensor`、`/dev/mma8452_daemon`、event5/6 就绪，100 Hz 原始数据与 gyro 零偏可读。新增 `robot_camera` 包：`/image_raw`（rgb8，~40 fps）、`/camera_info`、`/imu`（100 Hz，frame `camera_imu_link`）；5.29 s rosbag 录得 211 图/211 CameraInfo/530 IMU。2026-12-17 第二轮：`robot_camera` 改为 C++（V4L2 multi-planar DMABUF via dma-heap + RGA NV12→RGB888，内核 V4L2 SOF 时间戳转系统时间），实测 30 fps（CPU 13%）/60 fps（21%）、`/imu` 100 Hz（poll_delay_ms=4）、`/camera/imu_sync` 与图像同 stamp；标定工具与操作手册 `docs/hardware/CAMERA-IMU-CALIBRATION.md` 完成并自检通过（内参 0.53%、合成 bag 时间偏移 11.0/11.5 ms、旋转 0.53°）。残留：实机内参/外参/轴向标定需用户按手册操作，仅软件时间戳（无硬件触发），离线/实时防抖未实现，ISP/3A 模式切换与内核驱动重构未做，未纳入默认 bringup。
- [x] 更新 README、校准指南、板端外设 bring-up 学习记录、任务板/决策/审计/证据；VMware smoke 结果已记录，RK3588/实车与相机阶段仍未完成。

## 非目标
- 不覆盖/reset/清理启动前已有的任何 staged、unstaged 或 untracked 用户工作。
- 不修改 `app/urdf/` 参考目录作为模型事实源；不在设备安全门未通过前发出真车运动命令。
- 不将容器构建、x86_64 交叉验证或 mock/stub 结果写作 RK3588 真机验收。
- 不在未经板端来源/备份/恢复核验前写 DTS/内核/启动文件；不为稳像结果臆测效果或直接承诺实时化。
- 不默认启动 Astra；不保留 RPLIDAR 作为备用产品路径。

## 约束与假设
- 用户确认：LubanCat-5 V1 与 VMware 都用 ROS 2 Jazzy；YDLIDAR X2；Docker 内运行 Gazebo/RViz、经 VMware X11 显示；移除 RPLIDAR；Astra 保留但不默认启动；IMX415+MPU6050 数据验收后随整机默认启动；稳像先做离线评估。
- 板端既有记录为 Ubuntu 24.04.5/aarch64、Linux 6.1.172、Jazzy；2026-12-17 用户授权板端 DTS/驱动/重启并给出 cat/root 凭据，板端已接入并可 SSH。
- VMware 是 Ubuntu 22.04.5 x86_64；有 Docker、无 `docker compose` 子命令；既有 `robot-jazzy:latest` 是 linux/amd64，但内容未验证。VMware X11 可用，GLX unaccelerated；需实测 GUI 负载。
- Gazebo Classic 当前插件不可直接视为 Harmonic/`ros_gz` 可用；先做 Harmonic Ackermann/bridge vertical slice，再迁移模型和插件。
- 当前开工基线：HEAD `fe16cc2ceb9b8cb582f58042179e8317e893d511`，分支 `main...origin/main`。既有修改：`app/src/robot_bringup/{CMakeLists.txt,config/behavior_tree/navigate_simple.xml,config/ekf.yaml,config/nav2_params.yaml,launch/base.launch.py,urdf/robot.xacro}`、`app/src/robot_sim/{CMakeLists.txt,launch/simulation.launch.py,urdf/robot.gazebo,urdf/robot.xacro,urdf/robot_sim.xacro}`；未跟踪 `app/src/robot_ydlidar/`、`app/urdf/`、`targets/lubancat-5/board.png`。该清单仅冻结本轮起点，不代表这些文件由本任务新建。
- 既有根任务 `ROBOT-2026-12-14` 与其 CAN/BSP 状态独立保留；真车动力导航准入要求该任务中总供电复验和安全相关未决项有用户确认的通过证据。

## 方案要点
- **L1 结构**：`robot_description` 独占 URDF/Xacro/mesh 事实源；`robot_bringup` 管真实 Jazzy 进程和默认传感器策略；`robot_sim` 仅提供 Gazebo Harmonic 系统/桥接与仿真配置；VMware Docker 提供固定的 x86_64 集成验证环境；`targets/lubancat-5/` 只承载经证据验证的设备树/内核项目差量。真车与仿真共用 ROS topic/frame/参数语义，但仿真不能访问硬件驱动。
- **模块与接口**：默认 `/scan` 为 YDLIDAR X2，`laser` frame 由唯一模型发布；Gazebo 的 LaserScan/IMU/drive 经 `ros_gz` bridge，所有仿真节点使用 `use_sim_time=true`；导航地图路径由 launch 参数/安装 share 注入。camera/IMU 默认启用由统一 bringup 参数门控，验收前默认关闭、验收后按用户确认默认开启。
- **步骤**：①登记冻结基线；②完成 ROS 包/外部 SDK/硬件架构矩阵；③完善 Jazzy 包与唯一模型、删 RPLIDAR、重做传感器/导航 launch；④建 Docker CLI GUI 环境；⑤迁移 Gazebo 与 SLAM/Nav2 并验收；⑥加固校准工具与手册；⑦经用户硬件安全门做实机导航；⑧盘点并复用板端 IMX415/MPU6050 内核路径，逐层 bring-up、离线稳像并在门后启用 cam0 默认；⑨回归文档、审计与证据。
- **失败与回退**：各阶段在隔离分支/工作树状况下做小步可审阅改动，不重置现有工作；镜像保留可重建 Dockerfile/tag，失败可停掉容器无硬件影响；Gazebo 功能未验证时不切主仿真入口；硬件写操作先备份活动 DTB/启动项与恢复方法，缺一则停板端部署；校准异常立即急停/零速，恢复参数快照；任何门失败时只阻塞依赖该门的子项。

## 影响面与风险
- **写范围**：`app/src/` ROS 包、模型包、仿真配置、Docker 构建/运行文件；`tools/` 校准脚本；README/相关硬件说明；新增 `docs/workflow/tasks/ROBOT-2026-12-16-jazzy-navigation-camera.md`、任务板、决策、审计和证据；后续仅在获板端实际事实支持时改 `targets/lubancat-5/`。
- **风险**：Harmonic 插件、Astra vendor SDK 或 RKNN 可能在 Jazzy/x86_64/aarch64 上分别有不兼容项；VMware X11 性能可能不足；URDF 在途模型参数未必是已测量值；真实底盘安全复验、板端 SSH 和可恢复的 DTB 写入证据均未就绪。
- **缓解**：按平台列出 package/build/runtime 矩阵；先做最小垂直切片；不借模型默认值宣称标定通过；GUI 交互真实验证；用户控制硬件动作并逐门验收；板端 access blocker 不阻塞独立容器/代码/文档工作。

## 验证方式
- 逐包审查 `package.xml`、CMake/setup、launch/config、测试和 README 调用面；静态查找 Humble/Classical Gazebo/RPLIDAR/development-path 残留；按实际目标架构执行 colcon 构建和包级测试。
- 测试 `robot_description` 安装和 xacro 展开、链接/joint/frame 完整性、传感器默认与显式可选行为、地图和 use_sim_time 参数传递；Nav2 plugin/behavior 与 Ackermann 运动能力匹配。
- VMware 运行干净 Docker 构建并实际打开 Gazebo/RViz，检查 ROS graph/时钟/scan/odom/TF；从空场景运行 SLAM 建图、保存/重载、导航目标与障碍路线，留命令输出和 GUI 截图/录屏。
- 真车只由用户执行，按校准手册隔离电机/架车/低速顺序；仅在仿真和既有底盘安全门通过后开展带动力导航。
- 摄像头/陀螺仪用板端实际 kernel/DT/媒体/I2C/IIO 输出和采集样本作证；离线稳像用同步输入、同一处理实现与量化比较，不做未测性能外推。

## 回退方案
- 保留仓库在任务启动时已有 diff 和每步可审查修改；不使用 `git reset`、`git clean` 或整树覆盖。模型在迁移时复制/移动须保留原始内容于正常 Git 历史中，不清掉用户提供参考文件。
- 仿真容器由普通 `docker stop/rm` 停止；不将真实外设映射给容器，容器失败不影响实机服务。
- 真机导航失常先 E-stop、零速并断开驱动测试入口，恢复已记录的标定快照。
- DT/驱动/启动改动只有在板端备份可读且恢复方式可实际执行后由用户部署；启动失败按已验证的旧 DTB/启动项路径恢复。没有备份/启动介质证据则不写入。

## 2026-12-17 提交范围与后续待办

本次提交覆盖 2026-12-16/17 已验证的代码与文档：ROS 2 Jazzy 迁移与板端全量构建、Gazebo
Harmonic 仿真与 SLAM/Nav2、IMX415 + MPU6050 数据链与标定工具、CAN v6 E-stop（只锁
驱动电机，`0x106` + `/steer_cmd`）、RKNN YOLOv8n 重新导出与 NPU 实测、Astra 官方
OpenNI2 SDK 构建/加载，以及对应任务书、决策、审计和证据。

未纳入本次提交的既有/探索性文件：`tools/npu/check*.onnx`（探索性 ONNX，未用于当前
9 输出 RKNN 路径）、`targets/lubancat-5/board.png`（开工前既有参考图）等。它们保留在
工作区，不改变已验证路径。

后续待完善：

- [ ] Astra 设备链路：接入相机后验证 USB 枚举、图像/深度/CameraInfo、时间戳/帧与
  相对底盘外参；当前只有官方 SDK 构建 + 加载，枚举 0 个设备。
- [ ] E-stop v6 实车验证：烧录 `stm32/self-prj/build/Debug/self-prj.elf` 后，在架空/
  断动力条件下验证 E-stop 下转向/云台、驱动锁存、解除路径和 `/steer_cmd` 拒绝；确认
  E-stop 时转向/云台供电拓扑。当前未烧录、未实车验证。
- [ ] 相机标定与稳像：IMX415 内参/畸变、相机-IMU 外参/时间偏移/轴向映射、离线/实时
  防抖评估；当前为软件时间戳，无硬件触发同步，未做稳像。
- [ ] 真车导航：在仿真验收与 `ROBOT-2026-12-14` 总供电/急停/零速安全门关闭后，按
  手册重调 AMCL/定位参数并完成封闭场地导航。
- [ ] RKNN：COCO mAP 复测、INT8 量化（需可追溯校准数据集）、长时间稳定性与多核 NPU
  评估；当前只验证 640×640 FP16 单帧推理与 30 fps 相机输入下的节点吞吐。
- [ ] 运动租约/手柄 deadman/异常中断路径实机验证；保持“best-effort 软件保护，不是硬件
  截止”的边界。
- [ ] LubanCat-SDK 官方 BSP 构建/刷机/回退路径，以及板端内核/设备树来源对齐。
- [ ] GUI/RViz 交互与软件渲染实时率复验；真实场地 SLAM 地图、覆盖与回环评估。

## 2026-12-17 补充：E-stop 语义（CAN v6）

用户明确 E-stop 期间云台/转向允许转动、驱动电机仍需停止。已实现：

- 固件 E-stop engage/release 只停驱动轮（`ackermann_stop_drive()`），触发路径不再回正转向；`0x103` 云台保持可用；新增 `0x106` 转向命令，仅在 E-stop 且非标定会话时执行。解除后网关的零速 `0x101` 会按既有逻辑回正转向。
- 网关新增 `/steer_cmd`（`std_msgs/Float32`，度），仅 E-stop 激活时接受并 20 Hz 发送 `0x106`；E-stop 期间 `/cmd_vel` 仍拒绝。
- 验证：STM32 clean build 通过；板端 `robot_can_gateway` 构建及 `can_protocol`/`motion_test_lease` 2/2 通过；`vcan_test` 回环捕获 86 帧 10.00° `0x106`、40.00° 被拒绝；**未烧录、未实车验证**。详见 `docs/workflow/evidence/2026-12-17/estop-steer-gimbal.md` 与 `docs/workflow/decisions.md` `D-2026-12-17-05`。

