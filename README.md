# RK3588-STM32-ROS2-SLAM-Robot

基于 RK3588 + STM32F407 的 ROS 2 Jazzy Ackermann 机器人；导航与相机硬件能力按阶段验收

[![ROS2](https://img.shields.io/badge/ROS2-Jazzy-blue)](https://docs.ros.org/en/jazzy/)
[![FreeRTOS](https://img.shields.io/badge/FreeRTOS-10.3.1-green)](https://www.freertos.org/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-orange)](https://ubuntu.com/)
[![Linux](https://img.shields.io/badge/Kernel-6.1.172-blue)](https://www.kernel.org/)
[![CAN](https://img.shields.io/badge/CAN-500kbps-lightgrey)](#)
[![License](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

> 从零设计并实现的阿克曼双后驱自主导航机器人 — 独立完成硬件选型采购、通信总线调试、STM32 FreeRTOS 实时固件开发、RK3588 Linux BSP 与 ROS2 导航栈及 NPU AI 推理部署。

---

## 硬件拓扑

```
┌─────────────────────────────────────────────────────┐
│                   LubanCat-5 V1 主控板              │
│  CPU: 4×A76@2.4GHz + 4×A55@1.8GHz  │  NPU: 6 TOPS   │
│  OS: Ubuntu 24.04 + ROS2 Jazzy + Cyclone DDS        │
└──┬───────┬──────────┬────────────────┬──────────────┘
   │CSI    │USB       │CAN1 (原生)     │WiFi
   ▼       ▼          ▼                ▼
┌──────────────┐ ┌───────────────┐ ┌─────────┐    ┌────────┐
│ IMX415 相机  │ │ YDLIDAR X2   │ │MCP2515  │    │ VMware │
│ 视觉 (CSI)   │ │ 2D LiDAR     │ │SPI CAN  │    │ Gazebo │
└──────────────┘ └───────────────┘ └────┬─────┘    └────────┘
                          │ CAN Bus (500 kbps)
                          ▼
                    ┌─────────────┐
                    │  CAN 收发器  │
                    └──────┬──────┘
                           ▼
         ┌─────────────────────────────────┐
         │      STM32F407VET6 (MCU)        │
         │   Cortex-M4 @168MHz             │
         │   实时控制 & 传感器采集           │
         └──┬───────┬──────────┬───────────┘
            │       │          │
    ┌───────┘       │          └──────────┐
    ▼               ▼                     ▼
┌────────┐    ┌───────────┐    ┌──────────────┐
│SA870   │    │ QMI8658    │    │ 2× 编码器电机 │
│半桥驱动 │    │ 6轴 IMU   │    │ M1 M2        │
│PWM×4   │    │ I2C 400kHz│    │ 直流减速 30:1 │
└──┬──┬──┘    └───────────┘    └──────────────┘
   │  │        + 前轮转向舵机 SERVO4/PC9
   ▼  ▼
┌──────────────┐
│ 阿克曼双后驱底盘│
│  后驱+前轮转向 │
└──────────────┘
```

---

## 核心特性

- 🤖 **异构架构** — RK3588 (ROS2 + NPU) + STM32F407 (FreeRTOS) 通过 CAN 500kbps 实时通信
- 🗺️ **导航栈** — slam_toolbox + Nav2（Smac Hybrid-A* DUBIN + Regulated Pure Pursuit，Ackermann）；运行前需提供已审阅地图
- ⚡ **底盘控制** — STM32 1kHz PID 双后驱速度闭环；ROS Nav2 参数仍需按实测几何校准
- 👁️ **视觉与音视频路径** — `robot_webrtc` 单包提供 `robot_webrtc_av` / `robot_webrtc_data`：IMX415 cam0 + 相机背部 MPU6050 直读 I2C（V4L2 DMABUF/RGA、EIS、MPP H.264、RKNN YOLO26n-seg/depth、ALSA/Opus 音频、WebRTC）；标定工具与版本化标定记录在 `robot_calibration`（见 `docs/hardware/CAMERA-IMU-CALIBRATION.md`）
- 🔧 **Linux 平台** — 板端既有记录为 LubanCat-5 V1 Ubuntu 24.04.5、Linux 6.1.172、ROS 2 Jazzy
- 📡 **CAN 协议 v6** — 500 kbit/s，运动控制、运行时标定与遥测；含 E-stop token 握手、E-stop 期间独立转向 `0x106` 和 Flash 持久化
- 🛑 **E-stop 语义** — 锁驱动电机；云台与转向保持可控（`/steer_cmd` → `0x106`，按标定限幅）；驱动电机保持锁存制动，`/cmd_vel` 被拒绝
- 🎮 **隔离仿真** — VMware Docker + Gazebo Harmonic；默认 headless（`gui:=false rviz:=false`，2 ms 物理步长 + Nav2 composition，全 Nav2 RTF≈0.86–0.97）；已验证 open/obstacle 目标（RPP+Smac）、StopZone 停止、SLAM 建图/回环约束（5 条非相邻边）、保存/重载 + AMCL 导航；GUI/RViz 交互与真实场地 SLAM 仍待验收

---

## 硬件规格

| 模块 | 型号 | 接口 | 说明 |
|------|------|------|------|
| **主控** | LubanCat-5 V1 (RK3588) | — | 4×A76 + 4×A55, 6 TOPS NPU, Ubuntu 24.04, ROS 2 Jazzy |
| **MCU** | STM32F407VET6 | CAN + I2C + GPIO | Cortex-M4 @168MHz, FreeRTOS |
| **激光雷达** | YDLIDAR X2 | USB 串口 | 默认 ROS 传感器；端口与参数以 `robot_ydlidar` 配置为准 |
| **相机** | IMX415 cam0 | CSI | `/dev/video11`（rkisp_mainpath）；`robot_webrtc_av` 采集 1080p30 NV12 DMABUF；标定模式按需发布 `/robot_webrtc/av/image_raw` / `camera_info`；内参/外参由 `robot_calibration` 标定并产出 `calibration.yaml` |
| **IMU** | MCU QMI8658；相机背部 MPU6050（I2C3 0x68） | I2C | `robot_webrtc_av` 直读 `/dev/i2c-3`（1 kHz ODR，实测 ~588 Hz）；标定模式发布 `/robot_webrtc/av/imu_debug`；轴向/外参由 `robot_calibration` 标定 |
| **电机驱动** | SA870 半桥 | PWM + GPIO | 两路半桥驱动后驱电机 M1/M2 |
| **编码器电机** | 520 编码器电机 ×2 | HX254 | 后驱双电机，线数 11, 减速比 ~30:1；前轮转向 SERVO4 |
| **CAN 控制器** | MCP2515 (SPI0, 8MHz) | SPI | RK3588 侧 SocketCAN can0；STM32 侧为原生 CAN1 |
| **电池** | 12V 10A 21000mAh | XT60 | 系统总电源 |
| **降压模块** | LM2596 | — | 12V→5V/1.8V 多路输出 |

---

## 软件架构

```
┌──────────────────────────────────────────────────────────────┐
│                      应用层 (ROS2 Nodes)                      │
│                                                              │
│  ┌─────────────────┐  ┌─────────────────┐                    │
│  │   导航与感知     │  │   硬件接口       │                    │
│  │  · SLAM Toolbox │  │  · CAN Gateway  │                    │
│  │  · AMCL 定位    │  │  · YDLIDAR X2  │                    │
│  │  · Costmap 代价 │  │  · IMX415 相机 │                    │
│  │  · Planner 规划 │  │  · Teleop 手柄 │                    │
│  │  · RPP + Smac   │ │  · Diagnostics │                    │
│  │  · BehaviorTree │  └────────┬────────┘                    │
│  └────────┬────────┘           │                             │
│           │           ┌────────┴────────┐                    │
│           │           │   AI 推理        │                    │
│           │           │  · YOLO NPU     │                    │
│           │           └────────┬────────┘                    │
│           │                    │                             │
├──────────────────────────────────────────────────────────────┤
│                    中间件层 (Middleware)                      │
│  ┌──────────────────────────────────────────────────────┐    │
│  │  Cyclone DDS                                         │    │
│  │  Pub/Sub · Service/Action · QoS · Shared Memory      │    │
│  └──────────────────────────────────────────────────────┘    │
├──────────────────────────────────────────────────────────────┤
│                    操作系统层 (OS)                            │
│  ┌──────────────────────────────────────────────────────┐    │
│  │  Ubuntu 24.04 + Linux Kernel 6.1.172                 │    │
│  │  · socketCAN · UVC USB · I2C · GPIO                  │    │
│  └──────────────────────────────────────────────────────┘    │
└──────────────────────────────────────────────────────────────┘
```

### STM32 固件 (FreeRTOS)

下表是仓库既有固件记录，未在本轮 Jazzy/导航集成中复测；不要把它们当作当前机器人验收结果。

| 任务 | 频率 | CPU 占比 | 优先级 | 说明 |
|------|------|:---:|:---:|------|
| `vMotorControlTask` | 1kHz | 2% | High | 编码器读取 → 滑动窗口滤波 → 前馈+PID → PWM（双后驱+前轮转向） |
| `vIMUAcquireTask` | 250Hz | 9% | AboveNormal | I2C 读取 QMI8658, Mutex 保护共享数据 |
| `vCANTxSchedulerTask` | 1kHz | 5% | Normal | 协议 cadence：0x201 125Hz / 0x202 10Hz / 0x203-204 250Hz / 0x205 1Hz，非阻塞发送 |
| `vCommandDispatchTask` | 事件驱动 | <1% | AboveNormal1 | CAN RX ISR → TaskNotify 唤醒, 命令分发 |
| `vRTTTelemetryTask` | 2Hz | <1% | Low | 栈水位 + 运行时统计 + 遥测输出 |

历史构建记录曾报告总 CPU 占用 < 17%、IDLE 时间 > 83%；采样工况与当前固件版本需复核。

---

## 性能指标

### 电机控制

| 指标 | 数值 |
|------|------|
| 控制频率 | **1kHz** PID 双后驱速度闭环 |
| 编码器分辨率 | 11 线 × 4 倍频, TIM 硬件正交解码 |
| 有效速度范围 | -500 ~ +400 mm/s |
| 稳态误差 (中低速) | **< 10 mm/s** (\|V\| ≤ 200) |
| 双后驱一致性 | 差异 < 3% |

### CAN 总线

| 指标 | 数值 |
|------|------|
| 位速率 | 500 kbps |
| 总线利用率 | ~6% (峰值 ~900 帧/秒) |
| 帧调度 | 0x201 125Hz / 0x202 10Hz / 0x203-204 250Hz / 0x205 1Hz |
| 急停握手 | E-stop ENGAGE/RELEASE token 闭环 |

### Linux 实时性

当前板端内核为 `6.1.172`（未启用 PREEMPT_RT）；gateway 线程优先级配置在无 `CAP_SYS_NICE` 时会降级，属已知限制。

### 感知模型与工具链（YOLO26n-seg / YOLO26n-depth，RKNN 2.3.2+）

| 指标 | 数值 |
|------|------|
| 模型 | YOLO26n-seg（640 letterbox FP16）+ YOLO26n-depth（部署默认 640×480 stretch INT8，另有 768 FP16 基线） |
| 转换/运行时 | RKNN-Toolkit2 / `librknnrt` **2.3.2+（<2.5）**；内核 `RKNPU driver: v0.9.8` |
| 板端消费 | `robot_webrtc_av` 的 `PerceptionStage` 同帧双模型 + 后处理/融合（10 Hz 目标，详见 `app/src/robot_webrtc/README.md`） |
| 精度/基准 | COCO val2017 300 图 seg mask AP50 57.07（官方 57.06）；NYU Depth V2 654 图 depth δ1 0.781 / AbsRel 15.7%；完整矩阵与板端基准见 `tools/npu/yolo26/README.md` |

模型、导出/评测/基准脚本与结果统一在 `tools/npu/yolo26/`（旧检测资产已随旧包退役删除）；
模型部署到版本化目录 `/opt/robot_webrtc/current/models/`。

---

## 快速开始

### 前置要求

- **RK3588 (LubanCat-5 V1)**: Ubuntu 24.04, ROS 2 Jazzy, colcon, Linux 6.1.172, SocketCAN（MCP2515）
- **STM32**: CMake Debug preset（`stm32/self-prj`）+ J-Link CLI
- **硬件**: CAN 总线已连接, 终端电阻 120Ω ×2

### 1. 克隆仓库

```bash
git clone https://github.com/<your-org>/RK3588-STM32-ROS2-SLAM-Robot.git
cd RK3588-STM32-ROS2-SLAM-Robot
```

### 2. STM32 固件编译与烧录

使用 `stm32/self-prj` 的 CMake Debug preset 构建，再用 J-Link CLI 烧录（详见 `stm32/self-prj/README-debug.md`）：

```bash
cd stm32/self-prj
cmake --preset Debug && cmake --build --preset Debug -j 4
```

### 3. ROS 2 Jazzy 构建

板端 Jazzy 主机或已准备好目标架构依赖的环境中，按目标设备解析 `rosdep` 后构建。VMware 隔离仿真步骤见 [`docs/hardware/VM-SIMULATION.md`](docs/hardware/VM-SIMULATION.md)；其容器无网络、无 RKNN runtime。

```bash
cd app
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to robot_bringup
source install/setup.bash
```

当前工作区为 7 个包：`robot_webrtc`、`robot_calibration`、`robot_bringup`、
`robot_can_gateway`、`robot_description`、`robot_sim`、`robot_ydlidar`；旧的相机/AI
运行时包已删除。板端同步统一用 `tools/sync_code_to_board.sh`
（同步 `app/src/` 全部包、`web/`、`tools/webrtc/`、`models/`、`deploy/board/`）。

- 感知需要板端 `librknnrt` **2.3.2+**（用户态 `/home/cat/.local/lib` 或系统
  `/usr/local/lib`；构建/转换/基准见 `tools/npu/README.md` 与 `tools/npu/yolo26/README.md`）。
- 构建：`colcon build --base-paths src`（或 `--packages-select robot_webrtc robot_calibration`）。

### 4. 启动底盘与传感器

```bash
# CAN 网关 + EKF + YDLIDAR X2 + robot_webrtc AV/Data（默认 use_webrtc:=true）
ros2 launch robot_bringup demo.launch.py

# 只起控制/遥测（不起 AV），或只起 AV
ros2 launch robot_bringup demo.launch.py use_webrtc:=true use_av:=false use_data:=true
ros2 launch robot_bringup demo.launch.py use_webrtc:=true use_av:=true use_data:=false

# AV 标定/调试模式（先停运行时 robot_webrtc_av；产出/加载 calibration.yaml）
ros2 launch robot_webrtc calibration.launch.py calibration_file:=/home/cat/robot-calibration/calibration.yaml

# 标定工具（相机内参/IMU/相机-IMU/版本化记录）
ros2 run robot_calibration calibrate_camera.py --self-test
ros2 run robot_calibration build_calibration_record.py --help

# Nav2 仅在提供现场审阅过的地图后显式启用
ros2 launch robot_bringup demo.launch.py use_navigation:=true map:=/absolute/path/to/reviewed-map.yaml

# VMware Docker / Gazebo Harmonic 仿真
bash app/docker/build.sh
bash app/docker/run.sh
# 容器中：colcon build --symlink-install --packages-up-to robot_sim
# 然后：ros2 launch robot_sim simulation.launch.py
```

### 5. 手柄遥控

```bash
ros2 launch robot_bringup teleop.launch.py
```

---

## ROS2 功能包

| 包名 | 描述 | 类型 |
|------|------|------|
| `robot_description` | 统一 Xacro/URDF 与传感器 TF（几何目前仍需实测） | 自研 |
| `robot_can_gateway` | socketCAN ↔ ROS2 桥接、阿克曼双后驱运动学与诊断 | 自研 |
| `robot_bringup` | CAN/EKF/默认 X2 传感器与可选 SLAM/Nav2 编排 | 自研 |
| `robot_webrtc` | AV 节点（采集/EIS/编码/音频/RKNN 感知/WebRTC）与 Data 节点（控制仲裁/遥测/地图） | 自研 |
| `robot_calibration` | 相机/IMU 标定工具与版本化 `calibration.yaml`（schema `robot-calibration-v1`） | 自研 |
| `robot_sim` | Gazebo Harmonic/ros_gz Ackermann 仿真 | 自研 |
| `robot_ydlidar` | YDLIDAR 驱动；默认参数选择 X2 | 适配 |

---

## 项目目录结构

```
RK3588-STM32-ROS2-SLAM-Robot/
├── stm32/                  # STM32F407 固件 (FreeRTOS + HAL)
│   └── self-prj/           # 当前固件 (CMake Debug preset)
│       ├── Core/           # 应用代码 (PID/编码器/电机/IMU/CAN/RTT)
│       ├── Drivers/        # STM32F4xx HAL + CMSIS
│       ├── Middlewares/    # FreeRTOS 10.3.1
│       └── Third_Party/    # RTT / U8g2
├── app/                    # ROS2 工作空间
│   └── src/
│       ├── robot_description/  # 唯一安装模型源 (Xacro/URDF)
│       ├── robot_can_gateway/  # CAN ↔ ROS2 桥接
│       ├── robot_bringup/      # 启动文件 + 配置 (YAML)
│       ├── robot_webrtc/       # AV/Data 节点、WebRTC、感知、部署配置
│       ├── robot_calibration/  # 相机/IMU 标定工具与版本化标定记录
│       ├── robot_sim/          # Gazebo Harmonic 仿真
│       └── robot_ydlidar/      # 默认 YDLIDAR X2
├── targets/
│   ├── lubancat-5/         # LubanCat-5 设备树 overlay
│   └── rk3588/             # 旧 ATK 目标配置（历史）
├── sdk/                    # BSP SDK (RK3588)
├── tools/                  # 辅助工具 (标定/部署/巡线)
├── web/                    # Web 控制台静态资源（原生 ES modules + Canvas）
├── deploy/                 # VPS (signaling/coturn/Caddy) 与板端 systemd/安装回滚
└── docs/                   # 文档 (部署/仿真/标定/开发环境)
```

---

## License

MIT License — 详见 [LICENSE](LICENSE)
