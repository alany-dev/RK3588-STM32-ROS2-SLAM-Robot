# 决策记录：LubanCat-5 V1 迁移验收

## D-2026-12-19-01：移除 Astra 深度相机与相关集成
- **状态**：已采纳并完成；用户 2026-12-19 明确“不需要这个深度相机”
- **背景**：Astra RGB-D 此前仅为可选路径（默认关闭），板端未连接过设备；实际视觉链为 IMX415 cam0（`robot_camera`）。
- **决定**：
  1. 删除 `app/src/ros2_astra_camera/`（`astra_camera` 与 `astra_camera_msgs` 两个包）。
  2. 删除 `robot_bringup/config/astra_params.yaml`、`astra_rgb.yaml`；`sensors.launch.py` 仅保留 YDLIDAR X2，`demo.launch.py` 移除 `use_astra` 参数；`package.xml` 移除 Astra/v4l2_camera 可选集成说明。
  3. 删除 `targets/rk3588/rootfs/etc/udev/rules.d/56-orbbec-usb.rules`（Astra/Orbbec USB udev 规则）。
  4. `robot_ai` 默认图像 topic 从 Astra RGB 的 `/camera/color/image_raw` 改为现有 IMX415 的 `/image_raw`（launch 与节点默认参数）；深度障碍节点保留为通用可选能力，默认关闭。
  5. 更新 README、tools/README、VM-SIMULATION、robot_camera README 的当前说明；历史证据与审计记录保留原样。
- **验证**：仓库内除历史 workflow 记录与证据文件名外无 `astra`/`use_astra`/Orbbec/OpenNI 引用；修改的 Python launch 通过 `py_compile`，`package.xml` 通过 XML 解析；`app/src` 当前为 7 个 ROS 包。未在板端重跑 colcon。

## D-2026-12-17-05：E-stop 只锁驱动电机，云台/转向保持可控（CAN v6）
- **状态**：已采纳；固件与网关实现、构建和协议测试通过；尚未烧录实车，实车 E-stop 下的转向/云台动作待用户按安全门复验
- **背景**：用户 2026-12-17 明确“E-stop 期间云台/转向允许转动，驱动电机仍需停止”，解决 `D-2026-12-15-02` 留下的“E-stop 是否冻结云台/转向”未决项。
- **决定**：
  1. E-stop（`/emergency_stop` → CAN `0x102`）只锁存驱动电机。云台 `0x103` 保持接受；转向新增 `0x106`（`/steer_cmd`，`std_msgs/Float32`，单位度），仅在 E-stop 激活且非标定会话时执行。协议升为 v6，`0x101..0x105` 与 `0x201..0x206` 不变。
  2. 固件 E-stop engage/release 改为 `ackermann_stop_drive()`：轮速、v、ω 归零，保留当前转向脉宽；不再调用会回中的 `ackermann_stop()`。E-stop 期间的 0x101 超时同样只停驱动。`0x101` 在 E-stop 期间仍被忽略，`/cmd_vel` 仍被拒绝。**注意**：E-stop 解除后网关仍以 100 Hz 发送零 0x101 保活，固件按既有零速逻辑执行 `ackermann_set_cmd(0,0)` 回正转向；该回正来自正常零速命令，不是 E-stop 锁存路径。
  3. 固件 `0x106` 解析 ±90°，由 `ackermann_set_steer()` 按标定表 `min_deg..max_deg` 与脉宽限幅；由于 E-stop 已把 v 置零，只移动转向舵机，不驱动车轮。标定会话仍由 `0x105` 独占转向。
  4. 网关仅在 E-stop 激活（ROS 请求、MCU 状态或 release pending）且已收到 `/steer_cmd` 时以 20 Hz 发送 `0x106`；E-stop engage/release 清空转向目标缓存；非 E-stop 时拒绝 `/steer_cmd`；`/joint_states` 在 E-stop 转向时发布缓存角度。云台保活路径未改。
  5. 硬件安全语义不变：E-stop 是唯一物理停止；驱动电机锁存制动，转向/云台不提供推进力。该改动不把 ROS 软件租约升级为硬件截止。
- **验证**：STM32 固件 clean build 通过（text 132132 / data 616 / bss 37856，FLASH 25.33%）；板端 `robot_can_gateway` 构建通过，`can_protocol` 与 `motion_test_lease` CTest 2/2 通过；`vcan_test` 回环捕获 86 帧 `0x106`（10.00°），40.00° 被拒绝（0 帧）。未烧录、未在实车 E-stop 状态执行转向/云台动作。
- **证据**：`docs/workflow/evidence/2026-12-17/estop-steer-gimbal.md`、`firmware-build-estop-steer.log`、`board-tests.log`。

## D-2026-12-17-06：RK3588/Jazzy 目标平台、RKNN 与 Astra 验收
- **状态**：已采纳；RK3588/aarch64 Jazzy 全工作区 9 包构建通过，RKNN 在 NPU 上实测推理；Astra 驱动以官方 SDK 构建并加载，但板端无 Astra 设备（枚举 0 个），设备链路未验收
- **决定**：
  1. 目标平台以 LubanCat-5 板端 ROS 2 Jazzy 工作区为准；本轮 `/home/cat/work/robot-jazzy` 构建 `robot_can_gateway`、`robot_ai`、`robot_camera`、`robot_bringup`、`robot_description`、`robot_sim`、`robot_ydlidar`、`astra_camera`、`astra_camera_msgs` 共 9 包全部成功。
  2. Jazzy API/构建修复：`cv_bridge/cv_bridge.hpp`（robot_ai 与 astra）、`image_geometry/pinhole_camera_model.hpp`（astra）、`OnSetParametersCallbackType`（astra）、`constants.h` 补 `<cstdint>`；`robot_ai` 相对 `model_path` 通过 `ament_index_cpp` 解析到包 share；`astra_camera` 不再用空缓存变量阻塞 `find_library`，`OPENNI2_ROOT` 增加 `libs`/`sdk/libs` 搜索路径。
  3. RKNN：使用 RKNN Model Zoo v2.3.0 优化 ONNX 与 RKNN-Toolkit2 2.3.0 重新导出 `target_platform=rk3588` FP16 模型（9 个原始 head 输出）；转换脚本在构建前校验 9 输出契约并拒绝 Ultralytics 默认单输出 ONNX。板端安装 `librknnrt.so` 2.3.0；实测 `object_detector_node` 初始化 `640x640, 9 outputs, quant=0`，30 fps IMX415 输入下 `engine_.run` 约 42–43 ms/帧，5 s 处理 98 帧。
  4. Astra：使用 Orbbec 官方 OpenNI2 SDK 2.3.0.86 arm64（`sdk/libs`），设置 `ASTRA_CAMERA_BUILD_DRIVER=1` 与 `-DOPENNI2_ROOT` 构建通过；`list_devices_node` 加载厂商 `libOpenNI2.so`/`liborbbec.so` 后输出 `Found 0 devices`。板端 `lsusb` 无 `0x2bc5` 设备，因此不把驱动构建或库加载写作 Astra 设备验收；不得用系统通用 OpenNI2 冒充厂商 SDK。
- **验证边界**：RKNN 推理是板端 NPU 实测；Astra 只到目标架构构建 + SDK 加载 + 空枚举；未做 Astra 图像/深度/CameraInfo/外参验收。COCO mAP 未重测。RKNN 导出非逐字节确定性，校验目标、契约和板端推理而非文件哈希。
- **证据**：`docs/workflow/evidence/2026-12-17/target-jazzy-rknn-astra.md`、`board-colcon-build-full.log`、`board-rknn-detector.log`、`board-astra-list-devices.log`、`tools/npu/README.md`。

## D-2026-12-16-01：ROS Jazzy 与导航/相机集成采用分阶段硬件门
- **状态**：已采纳；ROS/Jazzy 迁移与 VMware 集成 smoke 已实现并部分验证，完整软件目标与硬件阶段仍未验收
- **决定**：新建独立根任务 `ROBOT-2026-12-16-JAZZY`，不合并或覆盖正在进行的 `ROBOT-2026-12-14` CAN/BSP 任务。先完整审计所有 ROS 包与实际目标架构；以 `app/src/robot_description` 为唯一 ROS 模型源；YDLIDAR X2 唯一默认雷达，删除 RPLIDAR，Astra 保留但绝不默认；以 VMware Docker + Jazzy + Gazebo Harmonic/`ros_gz` 完成 SLAM/Nav2 仿真；其后才准许通过既有底盘安全门开展真车校准/导航。IMX415 + 相机背部 MPU6050 最后接入，先离线评估稳像，数据验收后才将 cam0 加入默认整机启动。
- **理由**：用户已明确目标设备无深度相机、实际雷达型号为 X2、硬件运动要等待仿真与急停/零速安全门，且需要可复现的 Linux 外设教学记录；独立任务边界保留原 CAN/BSP 验收事实，不让导航更改稀释它。
- **安全边界**：用户执行板端写入、重启、内核/DTB 操作和真机测试；缺少可读备份/恢复路线不安排板端写。当前可用 SSH 主机列表未配置 LubanCat 连接，板端摄像头阶段等待主机访问或用户提供原始只读输出。
- **验证与回退**：以可重复 Docker 构建、实际 X11 Gazebo/RViz 操作、SLAM 保存/重载、Nav2 障碍导航、分平台 Jazzy 构建测试、真机原始安全/传感器证据验收；每阶段失败仅停止其依赖后续，保留在途改动与启动/标定恢复路径。
- **当前进度**：VMware x86_64 Jazzy 五包构建、Gazebo Harmonic spawn、地图加载/AMCL、关键 TF 与一次宽容差短 Nav2 goal 已验证。oracle map 上 NavFn 规划器生成绕过 cylinder 的路径，但 Nav2 车辆跟踪停滞、重试后取消，根因未定位，因此障碍绕行未通过；SLAM 覆盖/回环、碰撞停止、RViz 交互/实时性能、RK3588 目标构建、真车与 IMX415/MPU6050 阶段均未验收。相机仍依赖板端接线和 kernel source 事实。**2026-12-17 更新**：仿真 RPP/SLAM/StopZone、板端相机/IMU、RK3588 Jazzy 全包构建/RKNN/Astra 构建与 E-stop v6 见后续决策与审计；Astra 设备、相机标定/稳像与真车阶段仍未验收。
- **证据**：`docs/workflow/tasks/ROBOT-2026-12-16-jazzy-navigation-camera.md`、`docs/workflow/audit/ROBOT-2026-12-16-JAZZY.md`、`docs/workflow/evidence/2026-12-16/jazzy-harmonic-nav-smoke.md`。

## D-2026-12-14-01：最小 CAN 网关先端到端跑通
- **状态**：已采纳（取代原先按系统各层繁琐串行验收的首轮安排）
- **背景**：用户明确希望先用 J-Link 调试 STM32，同时把 ROS 2 上位机提升到 Jazzy 并在板端远程构建、运行、调试；首个闭环限定为 CAN gateway，先跑通再优化。
- **决定**：优先以 `stm32/self-prj` 的当前协议为权威，修正/核实 ROS 端契约，板端 MCP2515 配好后做真实双向 CAN 与 ROS 话题验证。雷达、导航及其余外围不进入首轮闭环。
- **理由**：先得到最短可运行系统，减少跨功能相互依赖，同时不牺牲安全协议。
- **影响**：板端已存在 ROS 2 Jazzy，但当前运行时 SPI0 disabled、没有 MCP2515 SPI device 或 CAN interface；需要官方 BSP 路线提供有效 overlay，再由用户部署。

## D-2026-12-14-02：最终 BSP 按用户指定 LubanCat-SDK 流程重建
- **状态**：已采纳；官方仓库内容与正式构建步骤待审阅；当前板端 6.1.172 来源仅保留为背景
- **决定**：最终目标 BSP 来源为 `https://github.com/xiahang10/LubanCat-SDK.git`；SDK 单独版本锁定并复现，项目只维护可审查的板级配置差量及构建/部署/回退指引。当前板端 6.1.172 的来源不再阻挡 CAN 网关联调，也不代表最终部署基线。
- **理由**：使用用户指定的官方流程形成统一最终 BSP，同时保持项目差量可审查、可重放。
- **历史证据**：归档 snapshot manifest commit `5ebf20b970d8bc2d9961bf9163779471a5ae2f64`，kernel revision `32112b00d20a7b72b59ad21b068c1541da6fc0d2d`、版本 `6.1.99`。只作为旧版本背景，不作为目标部署产物。
- **下一步**：审阅指定仓库的板型支持、构建入口和产物部署步骤；CAN 网关联调先在现有可用环境推进。

## D-2026-12-14-03：板端与硬件操作由用户执行
- **状态**：已采纳
- **决定**：用户执行板端写入、重启、内核/DTB安装、MCU烧录和真机验收；Lead 提供审查过的命令、备份、回退及每轮一个操作步骤。
- **理由**：保留用户对实际设备和不可逆动作的控制，并让实机证据由实际操作者提供。
- **影响**：Lead 不将板端只读 SSH 事实等同于安装成功；下一关以用户给回的原始输出为判据。

## D-2026-12-14-04：Linux 外设生产路径优先复用内核驱动
- **状态**：已采纳
- **决定**：使用现有 MCP2515 等内核驱动，项目自有 DTS、内核配置差量及验收；教学型从零重写另立实验任务，不阻塞机器人功能。
- **理由**：优先验证设备树、总线、电气连接和数据链；从零重写会扩大首轮变量并引入额外 ABI/维护风险。

## D-2026-12-14-05：CAN 首测的时序与安全边界
- **状态**：已采纳
- **决定**：两端名义速率均 500 kbit/s；每个控制器各用合法时序，不要求相同采样点。先做本地 loopback，再 MCP2515↔STM32 隔离台架，电机驱动断开；验证帧、急停 fail-closed、序号/超时和错误计数。
- **已知 MCU 参数**：PCLK1 42 MHz，Prescaler 14，BS1 4 TQ，BS2 1 TQ，SJW 1 TQ；`42MHz/(14×(1+4+1))=500000 bps`，采样点 `(1+4)/6=83.33%`。MCP2515 晶振 8 MHz 是控制器时钟，不是 CAN 位速率。
- **影响**：CAN 接口出现或 DTS 节点存在本身不算通信通过；必须有双向数据面及安全行为证据。

## D-2026-12-14-07：停止把归档 6.1.99 当作当前板生产源
- **状态**：已采纳
- **决定**：归档 LubanCat SDK snapshot 仅作为板级 DTS/overlay 参考，不用于构建或部署当前板的内核、模块或 DTB。板端运行 `6.1.172-1` 的内核包标为自定义 `linux-upstream`，没有可追溯的 APT 源/commit；启动分区 DTB、uEnv、overlay 也无 dpkg 归属。先取得确切 6.1.172 source/config/boot 生成源；若不可得，建立并锁定新的兼容基线，再安排任何板端部署。
- **理由**：6.1.99 与 6.1.172 的 ABI、配置和启动产物来源均未证明匹配；直接混用会使模块、设备树或启动链失配。
- **证据**：`docs/workflow/evidence/2026-12-14/sdk-board-package-provenance.txt`。
- **影响**：MCP2515 先利用板端现有 `CONFIG_CAN_MCP251X=m` 做只读配置/运行链核对；在来源门关闭前不构建或安装归档 SDK 产物。

## D-2026-12-14-08：当前 STM32 Debug 构建进入硬件验收待测
- **状态**：进行中
- **决定**：以 `stm32/self-prj` 的 Debug preset 生成物作为 J-Link 验收输入；构建已通过，烧录/verify、复位运行、GDB 断点和 RTT 采集必须由用户在当前探针和目标板上执行并保存原始输出。
- **证据**：`stm32/self-prj/README-debug.md`；构建结果为 82/82，`text=121840`、`data=568`、`bss=37704`，ELF 2,370,252 bytes。
- **影响**：在用户返回当前 ELF 的硬件证据前，J-Link 子任务和 CAN 台架门保持“进行中/待测”。

## D-2026-12-14-06：保留现存在途改动
- **状态**：已采纳
- **决定**：现存 357 项 staged 改动作为用户/项目在途工作保护；不执行 reset、整树覆盖或整树清理。迁移时先检查具体文件、调用方和目标假设，再按清晰写范围修改。
- **证据**：`docs/workflow/evidence/2026-12-14/repo-baseline.txt`。

## D-2026-12-15-01：CAN 链路实测修复集（板端 DTB/IRQ + STM32 栈 + mcp251x 驱动）
- **状态**：已采纳；板端验证通过
- **背景**：CAN 端到端闭环中实测发现三层独立故障：(1) U-Boot 实际未应用 uEnv overlay，SPI0 保持 disabled；(2) STM32 在 gateway 运行一段时间后停止遥测，J-Link 读取 PC 停在 `vApplicationStackOverflowHook`、当前 TCB 为 `rttTask`，`cantxTask` 栈高水位仅 17 words；(3) 0x205 状态帧在邮箱满时被丢弃（`drop_cnt=319`）；(4) `mcp251x` 的 DT 中断写为 `<14 2>`（edge falling），芯片脱离 normal 模式（CANSTAT=0x80 CANCTRL=0x87）后 `tx_busy` 永久粘住、中断静默。
- **决定**：
  - 板端启动 DTB 由基础 DTB + MCP2515 overlay 静态合并安装（备份 `pre-static-dtb-20261215-134622/`），并将中断从 `<14 2>` 改为 `<14 8>`（level-low）；
  - STM32 扩大 `cantxTask` 栈 192→384、`rttTask` 栈 192→512；0x205 改为发送成功才更新 `last_status` 并在下一轮重试；
  - `mcp251x` 驱动增加 100ms 周期看门狗：`tx_busy` 超 500ms 时检查芯片模式，若脱离 normal（CANSTAT REQOP 非 0 或 CANCTRL=CONF）则 `hw_reset` + `setup` + `set_normal_mode` 并清 `tx_busy`；已安装到 `/lib/modules/6.1.172/kernel/drivers/net/can/spi/mcp251x.ko`，原模块备份 `.bak-orig`；同时提供 debugfs `mcp251x/regs` 只读寄存器转储。
- **理由**：所有修复均基于实测寄存器/PC 现场，分别消除已验证的根因；电平触发符合 MCP2515 低有效 INT 引脚语义。
- **影响**：`can0` 500k 正常；遥测 0x201/202/203/204/205 稳定；E-stop 握手成功；零速 `/cmd_vel` 经 gateway 以 0x101 发出；偶发瞬时 ENOBUFS 来自 can0 `qlen=10` 满队列，未再导致链路失效。详细证据 `docs/workflow/evidence/2026-12-15/`。

## D-2026-12-15-02：下位机 RTOS 可靠性自检与修复（J-Link 供电阶段）
- **状态**：已采纳；J-Link 供电下实测验证
- **发现与修复**：
  - 运行时统计：`getRunTimeCounterValue()` 的 32 位 DWT 周期计数 25.57 s 回绕导致 FreeRTOS 丢弃区间、百分比出现 `IDLE 15938%`；改为 64 位累计 + `CYCCNT>>14`（约 10.25 kHz），实测 `IDLE 89%`；
  - 调度节拍：`vCommandDispatchTask` 混用 10 ms 通知等待与 `vTaskDelayUntil(5 ms)`；改为单一 5 ms `ulTaskNotifyTake`，`vIMUAcquireTask` DMA 失败后重锚定周期；
  - RTT 控制台：`cmd/a1/a2` 零初始化、检查 `sscanf` 返回值、缺参/非法索引输出 usage 并拒绝执行；
  - 实测解析缺参命令使 `cmdTask` 栈水位降到 6 words（1024 B 栈），故 `cmdTask` 栈扩为 512*4（2048 B），复测最低 262 words；
  - 故障诊断：栈溢出/malloc 失败钩子记录 `g_rtos_fault_code/g_rtos_fault_task` 并输出 RTT；`Error_Handler` 输出 LR；HardFault/MemManage/BusFault/UsageFault 输出异常栈帧与 CFSR/HFSR/MMFAR/BFAR（栈指针检查 RAM 范围）；
  - IMU DMA：`s_imu_task` 改 `volatile`，超时/错误路径清迟到通知；
  - `rtt_scope_output()` 原本无调用点，接入 cmdTask（10 ms 节流），实测 J-Scope ch1 输出 4304 字节。
- **未改变约定**：E-stop 期间网关仍以 20 Hz 发送 0x103 保活，协议未规定 E-stop 冻结云台；固件未加拦截，作为待用户确认的设计问题记录（若要 fail-closed 覆盖云台/转向需同步改网关与协议审计）。**后续**：用户 2026-12-17 明确 E-stop 允许云台/转向转动、驱动电机仍需停止，已由 `D-2026-12-17-05` 实现 CAN v6 `0x106` 与 `/steer_cmd`。
- **证据**：`docs/workflow/evidence/2026-12-15/rtt-final-after-reliability-fixes.log`、`rtt-console-missing-arg-test.txt`、`final-bus-after-reliability-fixes.txt`、`gateway-final-after-reliability-fixes.log`、`rtt-scope-ch1-after-fix.bin`、`stm32-reliability-fixes.diff`；方法沉淀 `docs/workflow/practices/004-stm32-freertos-reliability-debugging.md`。

## D-2026-12-15-03：总供电现场四现象的下位机修复（IMU 阻塞读、8870 制动、舵机 PWM、OLED 整帧）
- **状态**：已采纳；J-Link 供电下构建/烧录/RTT 验证通过，真实执行器与屏幕显示待开总供电复验
- **触发**：用户 17:33 开总供电后报告：后轮不锁定、前轮转向不回正、云台抖动（俯仰最明显）、OLED 切屏频繁/碎片化。
- **现场证据（J-Link 只读）**：`imuTask` 运行时统计 88% CPU；PC 采样集中在 `HAL_I2C_Mem_Read_DMA` 的 BUSY 轮询；I2C2 CR2=0x182A、SR2 BUSY 置位；`hi2c2.State`/`hdma_i2c2_rx` 卡死。TIM13 软件 PWM 时基在跑（CNT/CCR1/s_slot 变化），`s_pulse` 位于 `0x20008688`。
- **决定**：
  1. IMU 采集按用户授权改回阻塞式 `imu_read_6axis()`（10 ms 传输超时），移除任务路径上的 I2C DMA/中断回调；每次读取前检查 `hi2c2.State==READY` 且 SR2 BUSY=0，否则 `HAL_I2C_DeInit + MX_I2C2_Init` 丢弃本样本，下一 4 ms 周期重试。实测 `imuTask` 88%→12%、IDLE 82%、堆 16488/16224、栈水位 motor 111/imu 170/cantx 205/cmd 382/rtt 309。
  2. 零输出（零速、E-stop、超时、初始化）`motor_apply()` 由 IN1=IN2=0（coast）改为 IN1=IN2=100%（CCR=PWM_PERIOD+1，整周期高电平，8870 制动），与 DRV8870/SA8870 双输入 H 桥真值表一致；旧 TB6612 工程同样是零速短接制动。改动只在 `motor.c` 的零输出分支，不改变正反向驱动。
  3. 舵机软件 PWM：TIM13 中断优先级 6→4（高于 CAN/I2C/SPI/DMA 的 5，且该 ISR 不调用 FreeRTOS API）；update ISR 先写 CCR 再拉高，避免抢占造成比较值滞后；若 CNT 已越过目标脉宽则跳过本时隙，避免输出整时隙长脉冲。中位保持实车标定值 SERVO2=1455/SERVO3=1400/SERVO4=1435 µs（不改成通用 1500），`us_per_deg` 改按中位到最近机械限位的跨度计算。
  4. OLED：`rttTask` 的 500 ms 周期不再每次都重绘，改为 1 Hz 且显示值无变化直接返回；重绘整帧用一条 CS 低电平事务（先发 0x21 0x00 0x7F + 0x22 0x00 0x07 水平窗口，再发 1024 B），替代 u8g2 的分页 8 次传输，避免撕裂。
- **理由**：I2C DMA 卡 BUSY 是 CPU 饥饿和 OLED 撕裂的直接上游根因；阻塞读带 BUSY 恢复把“卡死”收敛为丢一帧样本，可靠性优先且可复现。8870 制动是零速锁定缺失的最小修复。舵机与 OLED 的改动都只影响输出时序，不改协议/控制语义。
- **未决/待总供电复验**：舵机是否完全消除抖动、转向是否回到标定中位（若仍偏，需要重新标定安装角而不是改 1500）；OLED 实际显示与消隐效果；后轮制动锁止与驱动板发热。
- **证据**：`docs/workflow/evidence/2026-12-15/rtt-final-blocking-imu-oled-servo-fix.log`、`stm32-blocking-imu-brake-servo-oled.diff`、`rtt-imu-blocking-first.log`、`rtt-oled-fullframe.log`。

## D-2026-12-15-04：运行时标定表、前轮回正与启动舵机静音（CAN 协议 v5）
- **状态**：已采纳；J-Link 供电下固件构建/烧录/RTT/板端网关与 CLI 全链路验证通过；真实执行器动作待总供电复验
- **触发**：用户要求把 STM32 舵机/云台/前轮转向/底盘几何从编译期常量改为运行时标定，上位机可通过 CAN 与 ROS 参数下发并保存到 Flash；同时解决前轮不回正与偶发启动云台舵机杂音。
- **决定**：
  1. 新增 `Core/Inc/calib.h`、`Core/Src/calib.c`：23 个参数（tilt/pan/steer 各 6 个 + 轮径/减速比/编码器线数/轴距/轮距）。默认 tilt 1455/940/1970 µs、20.60 µs/°、±25°；pan 1400/700/2100 µs、17.50 µs/°、±40°；steer 1435/660/2210 µs、31.00 µs/°、±25°；轮径 65.00 mm、减速比 30.0、13 线、轴距 218.00 mm、轮距 195.00 mm。`servo.c`、`gimbal.c`、`ackermann.c`、`encoder.c` 改为从运行时表读取；`main.c` 在 `motor_control_init()` 前调用 `calib_init()`。
  2. Flash：Sector 7 `0x08060000`，80 字节 `CalibRecord`（magic `0x43414C31`、version 1、length 68、`CalibConfig`、CRC32）。启动先默认值再校验 magic/version/length/CRC/参数范围，失败回退默认值。`calib_save()` 擦除后按 32 位字编程、每次编程短暂关中断、写后回读并复位数据缓存；实测 doubleword 编程会被 RTOS 中断打断并触发 PGS/PGA（HAL ErrorCode=0x0A），故改用 word 编程。SAVE 失败时 0x206 value 返回诊断位（阶段/索引/FLASH_SR/sector error）。
  3. 协议 v5：`0x104` CalibCmd（opcode 1..7；参数 ID 1..23；int32 LE value；seq；flags）、`0x105` SteerTest（int16 角度×100、seq、flags）、`0x206` CalibReply（result/opcode/param/seq/value）。结果码 0 OK、1 UNKNOWN_PARAM、2 INVALID_VALUE、3 FLASH_ERROR、4 REJECTED_MOVING、5 BAD_FRAME、6 NOT_ACTIVE。0x103 解析放宽到 ±9000 厘度，由标定表限幅。
  4. 校验与安全：脉宽整数 500..2500 且 `min_us+20 <= center_us <= max_us-20`；`us_per_deg` 带符号、绝对值 5..300；`min_deg∈[-90,-1]`、`max_deg∈[1,90]`；底盘范围 10..500 mm、1..1000、1..1000 线、10..2000 mm、10..2000 mm。**移除跨字段一致性检查**：默认表恰好在上界，若要求 `max_deg*|us_per_deg| <= 可用脉宽跨度`，单改 `center_us`（如 1450）就会被拒绝，标定无法逐字段进行；输出始终限幅到 `[min_us,max_us]`，转向/云台按限幅后实际脉宽反算角度，安全由限幅保证。
  5. 会话：`SESSION` 启动前要求 idle-safe（两轮 |v|≤20 mm/s，且 E-stop 激活/命令超时/最后 0x101 为零），否则 REJECTED_MOVING；800 ms 无 SESSION/RAW/STEER 成功活动自动结束；会话启动锁电机、停阿克曼、转向/云台回中；会话中忽略 0x101 运动与 0x103 云台，RTT `motor`/`steer` 拒绝；会话中 E-stop release 不释放电机锁；结束时清 raw、转向回中、云台强制写标定中位（即使云台 disabled 也回中），按 CAN E-stop 状态保持/释放电机锁。`RAW_SERVO` 允许 min-60..max+60 并限制 500..2500；`STEER_TEST` 按表限幅并返回实际脉宽；`SET` 会话内或 idle-safe；`GET` 始终允许。
  6. 启动舵机静音：`servo_init()` 先拉低所有舵机引脚并保持暂停，等 `rtt_console_init()`、`imu_init()`、`imu_calibrate_gyro()` 完成后再 `servo_start()`；启动 TIM13 前先写首帧 CCR=tilt 中位、清计数器/标志，再启动 Base/OC 中断。RTT 打印 `SERVO: outputs muted until startup completes` 与 `SERVO: scan started at calibrated centers (...)`。针对“偶发启动云台杂音、轻动后消失”，让上电瞬间无脉冲、电源稳定后再从标定中位起振；真实总供电仍需复验。
  7. 可靠性细节：`calib_session_keepalive/raw/steer` 更新活动时间；`servo_resume_outputs()` 保留当前 `s_pulse`（含 raw）而非重置中位；`calib_rx_resume()` 把 Flash 擦写期间 FIFO 帧重新送入环形缓冲（E-stop engage 不丢，旧运动帧按年龄丢弃）；0x206 回复在 TX 邮箱满时排队重试；`calib_init()` 用 memcpy 读 packed record 消除 `-Waddress-of-packed-member`，`CalibRecord` 改为自然布局并静态断言 80 字节；`s_cfg` 的发布在 FreeRTOS 临界区内整体赋值（`calib_set_param`/`calib_restore_defaults`），编码器/舵机任务不会读到半更新的标定表。
  8. 网关：`can_protocol.hpp/.cpp` 增加 v5 帧编解码与 0x206 遥测识别；`can_interface.cpp` RX 过滤加 0x206；`kinematics` 运行期轮距/轴距；节点声明 23 个 ROS 参数（`tilt.*`/`pan.*`/`steer.*`/`chassis.*`），on-set 校验、SET 到 MCU、失败/超时回滚；启动逐个 GET 同步，启动 override 在同步后 SET；MCU 复位自动重同步；`/calibration/command` 服务（`robot_can_gateway/srv/CalibCommand`）支持 `enter/exit/servo_pulse/steer_deg/save/defaults/status`；会话期间拒绝 `/cmd_vel`、暂停 0x103、持续发零 0x101 与 200 ms SESSION 保活；`defaults` 清除主机 override 并以 MCU 默认值回填；`gimbal_cmd` 使用标定角度范围；`/joint_states` 使用标定转向限幅。单线程 executor 改为 2 线程 `MultiThreadedExecutor`，服务放在独立 Reentrant callback group，等待 0x206 时 100 Hz 定时器仍运行。
  9. 工具：`tools/robot_calibration.py` 支持 `status/dump/get/set/enter/exit/servo/steer/save/defaults`；`sync_build_can_gateway.sh` 同步网关与工具到板端并构建、跑 `can_protocol` CTest。
  10. 网关 CAN TX 抗抖动：板端 MCP2515 偶发 `hard_xmit called while tx busy` / `ENOBUFS`（can0 qlen=10）。`send_service_request` 对 0x104/0x105 发送最多重试 200 ms；`servo_pulse`/`steer_deg`/`exit`/`defaults` 在无回复时自动重发一次；校准会话期间不再发送 0x101（MCU 会话中本就忽略），降低队列压力。实测 10 次连续 `servo steer` + `steer -10` + `exit` 全部成功（`cli-servo-retry-test.log`）。
- **实测证据**：
  - 固件构建：`text=131896 data=616 bss=37856`，FLASH 132572 B（25.29%）、RAM 38472 B（29.35%），无 warning。
  - 原始 CAN：`can-calib-raw-test.log` 全部预期（GET 1435、SESSION OK、RAW 1500 OK、RAW 9999→2、STEER 0→1435、STEER -10→1125、STEER +30→2、SET 1445 OK、GET 1445、SET 2200→2、GET 仍 1445、END OK、RAW after END→6、SESSION/DEFAULTS/GET 1435/SAVE/END OK）。
  - Flash/重启：`jlink-flash-sector7.txt` 记录 `43414C31 00440001 ... C85E6B74`；`rtt-calib-boot.log` 打印 `CALIB: loaded flash (steer center=1435 us, wheel=65.00 mm)`；`jlink-calib-pulse.txt` 会话中 pan=1550/steer=1500、raw 标志置位，退出后回 1400/1435、raw 清零。
  - 网关：`gateway-calib-build.log` colcon build 与 `can_protocol` CTest 通过；`cli-calibration-session.log` enter/servo/steer/set/get/拒绝 2200/save/exit 全通过；`cli-defaults-persist.log` 复位后读回 1445、defaults 后 1435、save 后再复位仍 1435；`gateway-calib-run.log` 显示启动与复位后 `Calibration sync complete (23 MCU parameters)`；`cli-servo-retry-test.log` 连续 10 次原始脉宽与转向测试全部成功。
- **未决/待总供电**：真实舵机机械限位、直行中位、转向方向、云台启动杂音是否消失、编码器线数/轮径实测、低速里程计与转向方向；当前只验证了寄存器/脉宽/协议/Flash/网关，不把 J-Link 供电测试当作执行器实车验收。

## D-2026-12-17-01：仿真 IMU 插件与 Ackermann 控制器切换（MPPI → RPP）
- **状态**：已采纳；headless 仿真验证通过
- **背景**：`/sim/imu` 零消息因 world 未加载 `gz-sim-imu-system`（SDF 传感器存在但无发布者）。修后 97–100 Hz。MPPI 在 0.20 m/s Ackermann 上稳定输出 0.0404 m/s；离线副本（1000×40 固定噪声、Savitzky-Golay、Ackermann 约束）复现同一固定点，消融显示非对称加速度裁剪（`ax_min=-0.8/ax_max=0.5`）使采样速度向下偏置、softmax 平坦（ESS≈400/1000）；GoalCritic 权重 50 才能到 0.19。非传感器/桥/EKF/执行器问题。
- **决定**：world 加载 `gz-sim-imu-system`；`FollowPath` 改 `RegulatedPurePursuitController`（`desired_linear_vel=0.18`、`lookahead_dist=0.40`、`use_rotate_to_heading=false`、`allow_reversing=false`、曲率/代价减速）；Smac Hybrid-A* DUBIN（0.50 m）保留；`global_costmap.robot_radius=0.30`/`inflation_radius=0.45` 与 `local_costmap.robot_radius=0.20`/`inflation_radius=0.30` 形成 0.10 m 规划余量（否则纯追踪切弯触发 RPP footprint 碰撞检查）；目标容差 0.12 m/0.30 rad；`simulation.launch.py` 增 `gui:=false`。
- **理由**：RPP 确定性、无采样、与 RTF 解耦，适合 0.2 m/s Ackermann；0.30/0.20 规划/控制半径避免路径贴障；容差收紧到可判断精度。
- **验证**：oracle map `open_short` odom 0.116 m / AMCL 0.113 m / yaw 0.011；`obstacle_route` odom 0.062 m / AMCL 0.136 m / yaw 0.151；StopZone 距墙 0.326 m 触发 STOP、触发后位移 7 mm；SLAM 158×158@0.05 m、unknown 0.7%、保存/重载 + AMCL 导航成功。证据 `docs/workflow/evidence/2026-12-17/jazzy-rpp-nav.md`。
- **残留**：回环闭合未单独证明；AMCL 0.1 m 更新步长使停车后 AMCL 误差可达 0.165 m；仅 headless，GUI/RViz 未复验。

## D-2026-12-17-02：LubanCat-5 相机/MPU6050 设备树与数据链
- **状态**：已采纳；板端验证通过（标定/稳像未做）
- **背景**：用户授权板端 DTS/驱动/重启并说明 MPU6050 在 I2C3、IMX415 在 cam0。旧 DTB 中 i2c1/i2c3 与相机链 disabled；`CONFIG_INV_MPU6050_I2C` 未启用但 Rockchip `mpu6500_acc/mpu6500_gyro` 模块存在且不检查 WHO_AM_I。
- **决定**：备份当前 DTB 后静态合并 `rk3588-lubancat-i2c3-m0-overlay` + `rk3588-lubancat-5-cam0-imx415-1920x1080-60fps-overlay` + 项目 `mpu6050-i2c3-overlay`（i2c3 0x68 双 client：`mpu6500_acc`/`mpu6500_gyro`，`irq_enable=0`、`poll_delay_ms=10`、`layout=1`）；重启后 `imx415 1-001a` 枚举、`/dev/video11=rkisp_mainpath` 流式；`/etc/modules-load.d/robot-camera-imu.conf` 与 udev 规则（misc + evdev → root:video 0660）持久化；停旧 `eis-live.service` 释放 `/dev/video11`；新增 `app/src/robot_camera`（GStreamer 相机节点 + sensor-framework IMU 节点 + launch/config/README），帧名沿用模型 `mix415_optical_frame`/`camera_imu_link`。
- **验证**：相机 GStreamer 1280×720 NV12 取帧成功，ROS `/image_raw` rgb8 ~40 fps、`/camera_info`；MPU6050 原始 accel ≈0.926 g（chip X 为主）、gyro 零偏 ≈(−6.5,−4.6,−0.3) dps，100 Hz；5.29 s rosbag 211 图/211 CameraInfo/530 IMU，stamp 延迟约 12/4 ms。证据 `docs/workflow/evidence/2026-12-17/lubancat-camera-imu-bringup.md`。
- **未决**：相机内参/畸变、相机↔IMU 外参、IMU 轴向 `axis_rotation` 未标定；仅软件时间戳；离线稳像未评估；未纳入默认 bringup。

## D-2026-12-17-03：相机/IMU 数据链 C++ 化（V4L2 DMABUF + RGA + 内核时间戳 + 标定工具）
- **状态**：已采纳；板端构建与合成/实时验证通过，实机标定待用户实操
- **背景**：用户要求 camera 节点不能是 Python demo，需走原厂 V4L2/ISP/3A/RGA/零拷贝硬件链路，并补充可照做的标定步骤，为后续端侧实时防抖做准备。实测 Python GStreamer 节点约 40 fps、时间戳为软件时刻；rkisp mainpath 支持 multi-planar NV12 与 DMABUF import（不支持 EXPBUF）；RGA `imcvtcolor` 可用。
- **决定**：`robot_camera` 改为 ament_cmake C++ 包：`camera_node` 用 `/dev/dma_heap/cma` 分配 DMABUF 以 `V4L2_MEMORY_DMABUF` 采集 `/dev/video11`，RGA NV12→RGB888，发布 `/image_raw`(rgb8) 与 `/camera_info`（camera_info_manager 加载标定 YAML）；时间戳用内核 V4L2 `CLOCK_MONOTONIC` SOF 时间戳转换为系统时间；`max_fps` 限 30/60。`mpu6050_node` 用 C++ 读 evdev，`poll_delay_ms=4`（实测 100 Hz；10 ms 时 73/13 Hz 为 sensor-dev 行为），支持 `calibration_file`（gyro_bias_dps/accel_bias_mps2/accel_scale/axis_rotation）。`camera_node` 订阅 `/imu`，在帧时间戳+`sync_time_offset_sec` 处线性插值发布 `/camera/imu_sync`。新增标定工具（标定板生成、相机内参、IMU 静态/六面、相机-IMU 外参+时间偏移）与手册 `docs/hardware/CAMERA-IMU-CALIBRATION.md`。
- **验证**：30 fps 发布 CPU≈13%（单核）/60 fps≈21%；30/60 fps 与 `/camera/imu_sync` 同 stamp（240/240、150/150，稳态 0 miss）；`calibrate_camera.py --self-test` 焦距误差 0.53%、RMS 0.113 px；`calibrate_imu.py` 静态 gyro 噪声 0.09–0.12 dps；`calibrate_camera_imu.py` 自检 12.5 vs 12.3 ms、合成 bag 端到端 11.0 vs 11.5 ms、旋转误差 0.53°；`camera_info_url` 与 `calibration_file` 加载日志验证。
- **未决/限制**：实机内参、外参、轴向映射待用户按手册操作；软件时间戳对齐非硬件触发同步；ISP/3A 模式切换与内核驱动重构未实施；防抖（离线/实时）未实现；未纳入默认 bringup。

## D-2026-12-17-04：仿真默认 headless 与性能/定位优化
- **状态**：已采纳；headless 验证通过
- **背景**：用户要求默认关闭 GUI/RViz 显示并继续优化仿真。此前 headless 全 Nav2 RTF 约 0.43–0.49（GUI 更差），AMCL 停车后误差 0.165 m，回环闭合无独立证据。
- **决定**：`simulation.launch.py` 默认 `gui:=false rviz:=false`；`empty.world` 物理步长 1 ms→2 ms（1000→500 Hz）；`navigation.launch.py` 使用 `use_composition:=True`（`component_container_isolated`）；AMCL `update_min_d/a=0.05`、`alpha1..4=0.05`（仿真低噪声里程计，真车需重调）、目标容差 0.10 m/0.25 rad。回环闭合用 `slam_toolbox/graph_visualization` 的非相邻图约束作为可观测证据，不再依赖日志。
- **验证**：仅机器人 RTF 0.745→0.995（4 ms 为 0.88，lidar 720→360 无额外收益）；全 Nav2 RTF 0.43–0.49→0.861–0.971（scan 8.6–9.7 Hz、IMU 86–97 Hz、odom 43–49 Hz）；`open_short` odom 0.094/AMCL 0.111/yaw 0.006、`obstacle_route` odom 0.060/AMCL 0.109/yaw 0.035，均 SUCCEEDED，0 RPP collision/missed-rate；默认 launch 建图 20.11 m，44 节点/48 边含 5 条非相邻回环约束 (1,35)(1,36)(2,37)(2,38)(2,39)，地图 158×158@0.05 m、unknown 0.47%，`serialize_map` rc 0。证据 `docs/workflow/evidence/2026-12-17/jazzy-rpp-nav.md` §7。
- **残留**：GUI/RViz 交互与软件渲染实时率未复测；AMCL 参数需按真车重调；2 ms 步长/0.50 m 最小转弯半径仍是暂定参数；仿真地图非产品地图。
