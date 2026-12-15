# RK3588-STM32-ROS2-SLAM-Robot

基于 RK3588 + STM32F407 异构架构的 ROS2 全栈自主导航机器人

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
┌───────┐ ┌────────┐ ┌─────────┐    ┌────────┐
│ Astra │ │RPLIDAR │ │MCP2515  │    │ 远程PC  │
│ Pro   │ │A1      │ │SPI CAN  │    │ Rviz2  │
│ RGB-D │ │2D LiDAR│ └────┬─────┘   │ 监控    │
└───────┘ └────────┘      │         └────────┘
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
- 🗺️ **自主导航** — slam_toolbox 激光 SLAM 建图 + Navigation2 (AMCL 定位 + DWB 局部规划)
- ⚡ **硬实时控制** — STM32 1kHz PID 双后驱速度闭环，前馈补偿 + 积分分离/钳位/抗饱和
- 👁️ **AI 视觉推理** — YOLOv8n RKNN 部署于 RK3588 NPU (6 TOPS)，CPU 算力留给导航
- 🔧 **Linux 实时性** — LubanCat-5 V1 Linux 6.1.172 + CPU 隔离 + 线程优先级配置
- 🔌 **全栈自研** — 独立完成硬件选型/采购/接线/调试，CAN/I2C/USB 总线全部独立调通
- 📡 **CAN 协议 v5** — 500kbit/s，0x101/0x102/0x103 控制 + 0x104/0x105 运行时标定 + 0x201..0x206 遥测/标定回复；E-stop token 握手、邮箱满重试、Flash 持久化
- 🎮 **仿真支持** — Gazebo + URDF，真机/仿真 topic 接口一致，参数可复用

---

## 硬件规格

| 模块 | 型号 | 接口 | 说明 |
|------|------|------|------|
| **主控** | LubanCat-5 V1 (RK3588) | — | 4×A76 + 4×A55, 6 TOPS NPU, Ubuntu 24.04, ROS 2 Jazzy |
| **MCU** | STM32F407VET6 | CAN + I2C + GPIO | Cortex-M4 @168MHz, FreeRTOS |
| **激光雷达** | SLAMTEC RPLIDAR A1 | UART→USB | 360° 2D 扫描, 8.8Hz |
| **深度相机** | 奥比中光 Astra Pro | USB 2.0 | RGB-D, 640×480@30Hz |
| **IMU** | QMI8658 | I2C (400kHz) | 6 轴 (加速度计+陀螺仪) |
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
│  │  · AMCL 定位    │  │  · RPLIDAR A1   │                    │
│  │  · Costmap 代价 │  │  · Astra Camera │                    │
│  │  · Planner 规划 │  │  · Teleop 手柄  │                    │
│  │  · DWB 控制     │  │  · Diagnostics  │                    │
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

| 任务 | 频率 | CPU 占比 | 优先级 | 说明 |
|------|------|:---:|:---:|------|
| `vMotorControlTask` | 1kHz | 2% | High | 编码器读取 → 滑动窗口滤波 → 前馈+PID → PWM（双后驱+前轮转向） |
| `vIMUAcquireTask` | 250Hz | 9% | AboveNormal | I2C 读取 QMI8658, Mutex 保护共享数据 |
| `vCANTxSchedulerTask` | 1kHz | 5% | Normal | 协议 cadence：0x201 125Hz / 0x202 10Hz / 0x203-204 250Hz / 0x205 1Hz，非阻塞发送 |
| `vCommandDispatchTask` | 事件驱动 | <1% | AboveNormal1 | CAN RX ISR → TaskNotify 唤醒, 命令分发 |
| `vRTTTelemetryTask` | 2Hz | <1% | Low | 栈水位 + 运行时统计 + 遥测输出 |

**总 CPU 占用 < 17%**，IDLE 时间 > 83%。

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

### AI 推理 (RK3588 NPU)

| 指标 | 数值 |
|------|------|
| 模型 | YOLOv8n (FP16 量化) |
| 精度 (COCO mAP) | 37.3% |
| 纯 NPU 推理 | ~90 ms |
| 含前后处理 (CPU) | ~175 ms (~5-6 FPS) |
| NPU 负载 | ~30% (单核) |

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

### 3. ROS2 构建

```bash
cd app/
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

### 4. 启动机器人

```bash
# 一键全栈启动 (CAN + EKF + 传感器 + Nav2 + AI)
ros2 launch robot_bringup demo.launch.py

# 或分步启动:
ros2 launch robot_bringup base.launch.py       # CAN 网关 + EKF
ros2 launch robot_bringup sensors.launch.py    # LiDAR + 相机
ros2 launch robot_bringup navigation.launch.py # Nav2 导航
ros2 launch robot_ai ai.launch.py              # AI 目标检测
```

### 5. 手柄遥控

```bash
ros2 launch robot_bringup teleop.launch.py
```

---

## ROS2 功能包

| 包名 | 描述 | 类型 |
|------|------|------|
| `robot_can_gateway` | socketCAN ↔ ROS2 桥接, SPSC 环形缓冲区, 阿克曼双后驱运动学 | 自研 |
| `robot_bringup` | 真机启动编排 (CAN + EKF + 传感器 + SLAM + Nav2) | 自研 |
| `robot_ai` | YOLOv8n RKNN NPU 推理, 目标检测 + 障碍物发布 | 自研 |
| `robot_sim` | Gazebo 仿真 (URDF + diff_drive 插件 + 世界) | 自研 |
| `robot_rplidar` | RPLIDAR A1/A2 驱动 | 适配 |
| `robot_ydlidar` | YDLIDAR 驱动 | 适配 |
| `astra_camera` | 奥比中光 Astra Pro RGB-D 驱动 (OpenNI2) | 适配 |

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
│       ├── robot_can_gateway/  # CAN ↔ ROS2 桥接
│       ├── robot_bringup/      # 启动文件 + 配置 (YAML)
│       ├── robot_ai/           # NPU AI 推理
│       ├── robot_sim/          # Gazebo 仿真
│       ├── robot_rplidar/      # RPLIDAR 驱动
│       ├── robot_ydlidar/      # YDLIDAR 驱动
│       └── ros2_astra_camera/  # Astra 相机驱动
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
