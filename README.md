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
   │USB    │USB       │CAN1 (原生)     │WiFi
   ▼       ▼          ▼                ▼
┌──────────────┐ ┌───────────────┐ ┌─────────┐    ┌────────┐
│ Astra (可选) │ │ YDLIDAR X2   │ │MCP2515  │    │ VMware │
│ RGB-D        │ │ 2D LiDAR     │ │SPI CAN  │    │ Gazebo │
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
- 👁️ **视觉路径** — RKNN 检测器与深度障碍点云节点分离；IMX415 cam0 + 相机背部 MPU6050 C++ 数据链（`robot_camera`：V4L2 DMABUF + RGA，30/60 fps 图像 + 100 Hz IMU + 同 stamp 同步；标定手册见 `docs/hardware/CAMERA-IMU-CALIBRATION.md`）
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
| **深度相机** | IMX415 cam0（已接入数据链） / Astra（可选） | CSI / USB | 板端 IMX415 已枚举；C++ 节点输出 `/image_raw`（rgb8，30/60 fps，V4L2 DMABUF+RGA）；内参/外参待标定；Astra 不默认启动 |
| **IMU** | MCU QMI8658；相机背部 MPU6050（I2C3 0x68） | I2C | 内核 `mpu6500_acc/mpu6500_gyro` 驱动；ROS `/imu` 100 Hz；轴向/外参待标定 |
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
│  │  · Costmap 代价 │  │  · Astra 可选  │                    │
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

### AI 推理（2026-12-17 RK3588 板端实测）

| 指标 | 数值 |
|------|------|
| 模型 | YOLOv8n RKNN，`target_platform=rk3588`，FP16，640×640，9 个原始 head 输出 |
| 转换 | RKNN-Toolkit2 2.3.0；输入为 RKNN Model Zoo 优化 ONNX（见 `tools/npu/README.md`） |
| 板端运行时 | `librknnrt.so` 2.3.0，内核 `RKNPU driver: v0.9.8` |
| 单帧推理（`engine_.run`） | 约 42–43 ms |
| 节点吞吐 | 30 fps IMX415 `/image_raw` 输入下 5 s 处理 98 帧（约 20 帧/s，含前后处理与等待） |
| COCO mAP | 本轮未重新评测；不要引用旧记录中的精度数字 |

证据：`docs/workflow/evidence/2026-12-17/board-rknn-detector.log` 与 `target-jazzy-rknn-astra.md`。
旧版 README 中的“纯 NPU ~90 ms / 含前后处理 ~175 ms”来自未与当前代码对应的历史记录，
不再作为当前性能指标。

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

板端 Jazzy 主机或已准备好目标架构依赖的环境中，按目标设备解析 `rosdep` 后构建。VMware 隔离仿真步骤见 [`docs/hardware/VM-SIMULATION.md`](docs/hardware/VM-SIMULATION.md)；其容器无网络、无 RKNN runtime，也不含 Astra 厂商 SDK。

```bash
cd app
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to robot_bringup
source install/setup.bash
```

2026-12-17 板端（`/home/cat/work/robot-jazzy`）Jazzy 全工作区构建结果：9 个包全部通过（`robot_can_gateway`、
`robot_ai`、`robot_camera`、`robot_bringup`、`robot_description`、`robot_sim`、
`robot_ydlidar`、`astra_camera`、`astra_camera_msgs`）。其中：

- RKNN 检测器需要板端安装与 Toolkit 2.3.0 匹配的 `librknnrt.so`（`/usr/local/lib`），
  构建与转换见 `tools/npu/README.md`；找不到 RKNN 库时只构建深度投影节点。
- Astra 驱动默认跳过；设置 `ASTRA_CAMERA_BUILD_DRIVER=1` 并传入
  `-DOPENNI2_ROOT=<Orbbec OpenNI2 SDK 的 sdk/libs 目录>` 才构建。用 Orbbec 官方
  OpenNI2 2.3.0.86 arm64 SDK 构建已通过；板端未连接 Astra 相机时 `list_devices_node`
  枚举到 0 个设备，设备图像/深度链路仍未验收。
- 未安装厂商 SDK 而强制开启 Astra 时 CMake 明确失败，不会用系统通用 OpenNI2 冒充。

Jazzy 迁移中修正了 `cv_bridge/cv_bridge.hpp`、`image_geometry/pinhole_camera_model.hpp`
头文件、`OnSetParametersCallbackType` 回调类型、`<cstdint>` 缺失，以及
`astra_camera` 的 `OPENNI2_ROOT` 查找逻辑。

### 4. 启动底盘与传感器

```bash
# CAN 网关 + EKF + 默认 YDLIDAR X2（Astra 默认关闭）
ros2 launch robot_bringup demo.launch.py

# Astra RGB-D 与 AI 显式启用；需准备 SDK、相机 topic 与测量外参
ros2 launch robot_bringup demo.launch.py use_astra:=true use_ai:=true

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
| `robot_ai` | 深度障碍发布；RKNN 检测器按目标库条件构建 | 自研 |
| `robot_sim` | Gazebo Harmonic/ros_gz Ackermann 仿真 | 自研 |
| `robot_ydlidar` | YDLIDAR 驱动；默认参数选择 X2 | 适配 |
| `astra_camera` / `astra_camera_msgs` | Astra RGB-D；需兼容的 Orbbec OpenNI2 SDK | 适配 |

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
│       ├── robot_ai/           # 深度障碍 / 可选 RKNN 检测器
│       ├── robot_sim/          # Gazebo Harmonic 仿真
│       ├── robot_ydlidar/      # 默认 YDLIDAR X2
│       └── astra_camera/       # 可选 Astra 相机驱动（需厂商 SDK）
├── targets/
│   ├── lubancat-5/         # LubanCat-5 设备树 overlay
│   └── rk3588/             # 旧 ATK 目标配置（历史）
├── sdk/                    # BSP SDK (RK3588)
├── tools/                  # 辅助工具 (标定/部署/巡线)
├── docs/                   # 文档 (部署指南/仿真指南)
```

---

## License

MIT License — 详见 [LICENSE](LICENSE)
