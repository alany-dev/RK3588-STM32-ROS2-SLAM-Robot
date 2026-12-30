# robot_webrtc 开发手册

状态：2026-12-23 第一版。适用范围：`app/src/robot_webrtc/` 及后续 AV/Data 感知、控制、传输相关代码。

本文定义 **代码放在哪里、模块如何分层、节点如何保持薄、怎么构建和测试**。行为、接口和验收以总规格 [robot_webrtc 原生音视频与感知全链路规格](../../.scratch/robot-webrtc-spec/spec.md) 为准；本文与总规格冲突时按总规格执行。目录细节、文件拆分和命名等工程实施细节如有歧义，可以按本文的分层原则微调，但不得改变层间依赖方向、可执行文件名、节点名和 ROS topic 名。后续实施票、代码评审和重构必须参考本手册；新增目录或改变分层规则时，同步更新本文和总规格的引用。

## 1. 当前基线与目标状态

当前 `robot_webrtc` 是一个 ament_cmake 单包，提供 `robot_webrtc_av` 和 `robot_webrtc_data` 两个可执行文件。已落地感知采集/帧租约（票 07）、EIS/IMU 稳定链路（票 08）、MPP 编码与发送队列（票 09）、AV WebRTC 视频推流与观众管理（票 11）和 Data 控制面/仲裁（票 13）；RKNN 感知、音频、遥测/地图等后续票按总规格接入。

当前代码的核心模块拆得不错：`ControlArbiter` 是纯状态机，`FramePool`/`FrameLease` 是 RAII 租约 + watchdog，`DebugTap` 与采集线程解耦，`WebRtcDataSession` 把 libdatachannel 回调排队到节点线程，`SignalingClient` 有 transport 抽象。问题不在这些核心类，而在外层组织：

- `include/robot_webrtc/`、`src/`、`test/` 都是平铺的，CMake 的三个静态库没有对应的目录边界；
- `command_arbiter_node` 约 803 行 / 183 行头文件，同时做参数、订阅、信令、WebRTC drain、session 注册、仲裁 tick、Nav2 取消闸门、E-stop、遥测和延迟统计；
- `robot_webrtc_av.cpp` 约 482 行，`AvNode` 定义在 `.cpp` 中，混合参数、采集线程、调试发布线程和诊断键构造；
- `control_protocol.hpp` 同时包含协议类型和 `LatencyStats`/`TelemetrySnapshot`；`image_convert` 同时包含 `FramePacer` 和转换函数；Data 节点自己重复了公共时间函数；
- 公共头文件直接 include `<rtc/rtc.hpp>`，但 CMake 把它当作可选依赖，缺 libdatachannel 时控制库其实无法编译；
- 单份 `config/robot_webrtc.yaml` 放两个节点的参数，默认值在成员初始化、`declare_parameter` 和 YAML 三处重复；
- 缺少 AV 节点级集成测试、launch/config 冒烟测试，以及一份讲清目录归属和依赖方向的开发文档。

**2026-12-23 基础重构（commit `2ea0118`）已完成**：头文件/源文件/测试已按 `common/`、`av/`、`control/` 归位，命名空间改为 `robot_webrtc::common` / `::av` / `::control`，CMake 按层拆分 `robot_webrtc_common`、`robot_webrtc_transport`、`robot_webrtc_av_core`、`robot_webrtc_control_core`、`robot_webrtc_control_node`，`FramePacer`/`LatencyStats`/`TelemetrySnapshot`/`CaptureDevice`/`WebRtcConfig` 已从混合头文件拆出，Data 节点类改名为 `ControlNode`，可执行文件名、节点名、topic 和消息契约保持不变。

**目标状态与剩余工作**：保持单包、两个可执行文件、节点名和 topic 名不变；核心库保持 ROS-free，节点类退化为薄壳，每个模块有固定目录、构建目标和测试位置。剩余工作按第 12 节后续阶段执行：AV 节点类提取与 Data 节点协作者拆分、按节点拆配置/launch、把 libdatachannel 真正做成可选（当前缺库仍会导致 transport 相关源文件无法编译），以及补 AV 节点/JSON/launch 测试。

## 2. 目标目录结构

```text
app/src/robot_webrtc/
├── CMakeLists.txt
├── package.xml
├── README.md
├── cmake/
│   ├── features.hpp.in
│   └── robot_webrtc.cmake              # 统一的 add_library / add_gtest 辅助
├── include/robot_webrtc/
│   ├── common/                         # 两个节点共用，不含节点策略
│   │   ├── auth/session_token.hpp
│   │   ├── capabilities/capabilities.hpp
│   │   ├── fallback/degradation.hpp
│   │   ├── json/json_object.hpp
│   │   ├── metrics/latency_stats.hpp
│   │   ├── time/
│   │   │   ├── clock.hpp
│   │   │   └── frame_pacer.hpp
│   │   └── transport/
│   │       ├── signaling_client.hpp
│   │       └── webrtc_config.hpp
│   ├── av/                             # AV 链路
│   │   ├── capture/
│   │   │   ├── capture_device.hpp
│   │   │   ├── capture_pipeline.hpp
│   │   │   └── v4l2_capture.hpp
│   │   ├── frame/
│   │   │   ├── frame_meta.hpp
│   │   │   ├── frame_pool.hpp
│   │   │   └── dma_buffer.hpp
│   │   ├── image/
│   │   │   ├── image_convert.hpp
│   │   │   └── debug_tap.hpp
│   │   ├── eis/                        # 后续：陀螺、平滑、warp
│   │   ├── encode/                     # MPP、软件兜底、NV12 缩放（票 09/12）
│   │   │   ├── encode_stage.hpp
│   │   │   ├── encoded_frame_queue.hpp
│   │   │   ├── video_encoder.hpp
│   │   │   └── video_scaler.hpp
│   │   ├── perception/                 # 后续：RKNN、seg/dep、后处理、跟踪、融合
│   │   ├── audio/                      # ALSA、Opus、AEC、PTT/半双工（票 10）
│   │   │   ├── audio_config.hpp
│   │   │   ├── audio_policy.hpp
│   │   │   ├── audio_types.hpp
│   │   │   ├── audio_diagnostics.hpp
│   │   │   ├── audio_codec.hpp
│   │   │   ├── echo_canceller.hpp
│   │   │   ├── audio_io.hpp
│   │   │   └── audio_pipeline.hpp
│   │   ├── webrtc/                     # AV PeerConnection、观众管理、av-control、frame_meta
│   │   │   ├── av_webrtc_session.hpp
│   │   │   ├── av_webrtc_bridge.hpp
│   │   │   ├── av_webrtc_runtime.hpp
│   │   │   ├── av_webrtc_diagnostics.hpp
│   │   │   ├── av_control_protocol.hpp
│   │   │   ├── adaptive_quality.hpp
│   │   │   ├── media_stats.hpp
│   │   │   ├── rtp_sync.hpp
│   │   │   └── frame_meta.hpp
│   │   │   # 私有实现头（仅 .cpp 使用）：av_media_handlers.hpp（RTCP SR/计数）
│   │   └── node/
│   │       ├── av_node.hpp
│   │       ├── capture_runtime.hpp
│   │       ├── debug_publisher.hpp
│   │       └── diagnostics_publisher.hpp
│   └── control/                        # Data/控制链路
│       ├── arbiter/control_arbiter.hpp
│       ├── protocol/
│       │   ├── control_protocol.hpp
│       │   └── motion_frame.hpp
│       ├── session/control_session.hpp
│       ├── transport/webrtc_data_session.hpp
│       ├── nav2/nav_cancel_tracker.hpp
│       ├── telemetry/telemetry.hpp
│       ├── estop/estop_monitor.hpp
│       └── node/
│           ├── control_node.hpp
│           ├── signaling_bridge.hpp
│           ├── rtc_bridge.hpp
│           ├── nav_cancel_gate.hpp
│           ├── estop_monitor.hpp
│           ├── telemetry_publisher.hpp
│           └── control_runtime.hpp
├── src/
│   ├── common/                          # 与 include/robot_webrtc/common 镜像
│   ├── av/                              # 与 include/robot_webrtc/av 镜像
│   ├── control/                         # 与 include/robot_webrtc/control 镜像
│   └── main/
│       ├── robot_webrtc_av_main.cpp
│       └── robot_webrtc_data_main.cpp
├── config/
│   ├── robot_webrtc_av.yaml
│   └── robot_webrtc_data.yaml
├── launch/
│   ├── robot_webrtc.launch.py           # 总入口，兼容 use_av / use_data
│   ├── av.launch.py
│   └── data.launch.py
└── test/
    ├── unit/common/
    ├── unit/av/
    ├── unit/control/
    ├── integration/av_node/
    ├── integration/data_node/
    └── launch/
```

`perception/` 是后续预留路径，**现在不创建空目录**；对应票实现时直接按此路径落文件。`av/audio/` 已随票 10 创建（`audio_config`/`audio_policy`/`audio_types`/`audio_diagnostics`/`audio_codec`/`echo_canceller`/`audio_io`/`audio_pipeline`），ALSA/Opus/WebRTC APM 头只出现在 `.cpp`，公共头不暴露第三方类型；`AudioPipeline` 自持音频线程，AV 节点只做参数/启停/诊断与 `/robot_webrtc/audio_state` 发布。`av/webrtc/` 已随票 11 创建（`av_webrtc_session`/`av_webrtc_bridge`/`av_webrtc_runtime`/`av_webrtc_diagnostics`/`av_control_protocol`/`frame_meta`），libdatachannel 类型只出现在 `.cpp` 与私有实现头（`av_media_handlers.hpp`，不安装、不进入公共 API）中，公共头通过 pimpl/forward declaration 隔离；WebSocket/DataChannel 回调只入队，信令/会话/编码器交互都在 `poll()/pump()` 的 owner 线程发生。票 12 在 `av/webrtc/` 新增 `adaptive_quality`（五档弱网控制器）、`media_stats`（媒体统计聚合）、`rtp_sync`（RTP/NTP 换算）与私有 `av_media_handlers.hpp`（注入时钟的 RTCP SR reporter 与 RTP/RTCP 计数），在 `av/encode/` 新增 `video_scaler`（RGA/CPU NV12 缩放）；时间函数经 `NowFn` 注入，不在核心逻辑里直接取真实时钟。新增未列出的模块前，先确认属于哪一层，并在本文补一行归属。

## 3. 现有文件迁移表

| 现在 | 迁移到 | 说明 |
|---|---|---|
| `capabilities.*` | `common/capabilities/` | 公共能力探测 |
| `fallback/degradation.*` | `common/fallback/` | 统一降级状态/探针退避/健康窗口回切/人工保持-重试（票 22） |
| `json_object.*` | `common/json/` | 公共 JSON 层 |
| `session_token.*` | `common/auth/` | AV/Data 共用会话鉴权 |
| `signaling_client.*` | `common/transport/` | AV 与 Data 各自的 PeerConnection 都要连信令 |
| `clock_offset.*` | `common/time/clock.*` | 删除 Data 节点里重复的 `now_monotonic` / `now_wall` |
| `control_protocol` 里的 `LatencyStats` | `common/metrics/latency_stats.*` | 通用延迟统计 |
| `image_convert` 里的 `FramePacer` | `common/time/frame_pacer.*` | 与图像转换解耦 |
| `frame_meta.*`、`frame_pool.*`、`dma_buffer.*` | `av/frame/` | AV 帧契约与缓冲池 |
| `capture_pipeline.*`、`v4l2_capture.*` | `av/capture/` | `CaptureDevice` 接口单独成头 |
| `image_convert.*`、`debug_tap.*` | `av/image/` | 文件职责收窄 |
| `robot_webrtc_av.cpp` | `av/node/av_node.*` + `main/robot_webrtc_av_main.cpp` | 节点类进头文件；线程/发布/诊断拆出 |
| `control_arbiter.*` | `control/arbiter/` | 纯状态机 |
| `control_protocol.*`、`motion_frame.*` | `control/protocol/` | 协议只做协议 |
| `control_session.*` | `control/session/` | 会话、角色、token 绑定 |
| `webrtc_data_session.*` | `control/transport/` | DataChannel 传输 |
| `WebRtcConfig` / `IceServerEntry`（现位于 `webrtc_data_session.hpp`） | `common/transport/webrtc_config.*` | 共享 ICE 配置，避免 AV 传输重复定义 |
| `nav_cancel_tracker.*` | `control/nav2/` | Nav2 取消闸门状态 |
| `TelemetrySnapshot` / `telemetry_json` | `control/telemetry/` | 从协议头拆出 |
| `command_arbiter_node.*` | `control/node/control_node.*` + `control/node/` 协作者 | 拆掉 god object |
| `robot_webrtc_data.cpp` | `main/robot_webrtc_data_main.cpp` | 只留 `main()` |
| `test/test_*.cpp` | `test/unit/{common,av,control}/`；节点测试到 `test/integration/data_node/` | 测试目录镜像源码 |

迁移后保持以下外部契约不变：可执行文件 `robot_webrtc_av` / `robot_webrtc_data`、节点名 `robot_webrtc_av` / `robot_webrtc_data`、ROS topic 名（含 `/cmd_vel_nav`、`/cmd_vel_selected`、`/cmd_vel`、`/robot_webrtc/av/image_raw`、`/robot_webrtc/av/camera_info`、`/diagnostics`、`/odom` 等）、消息 schema 和 `config/robot_webrtc.yaml` 兼容入口。

## 4. 分层与依赖方向

硬约束（评审不通过即需修改）：

1. **目标依赖图**
   ```text
   robot_webrtc_av     (可执行文件, 仅 main)
     -> robot_webrtc_av_node
     -> robot_webrtc_av_core
     -> robot_webrtc_common
     -> robot_webrtc_transport (按需：信令/WebRTC 基础)
   robot_webrtc_data   (可执行文件, 仅 main)
     -> robot_webrtc_control_node
     -> robot_webrtc_control_core
     -> robot_webrtc_common
     -> robot_webrtc_transport (按需：信令/WebRTC 基础)
   ```
   `common/transport` 的传输库单独作为 `robot_webrtc_transport`（依赖 libdatachannel/OpenSSL 等可选第三方），供两个 node 层和需要 WebRTC 传输的模块使用；第三方头文件不得出现在 `common` 之外的公共 API。
2. **单向依赖**：`main -> node -> core -> common`。`av/` 不得 include `control/`；`control/` 不得 include `av/`；`common/` 不得 include 两者。
3. **核心库线程/节点无关**：`*_core` 不得 include `rclcpp` 或 ROS 消息头；ROS 发布/订阅、action client、parameter、`rclcpp::Node` 只出现在 `*/node/` 层和可执行文件。纯逻辑要能用 gtest 不启动 ROS 测试。
4. **公共代码判定**：只有 AV 与 Data 都使用且不含节点策略的代码才放 `common/`。`signaling_client`、`session_token`、`json`、`clock`、`latency_stats`、`capabilities` 属于公共；`ControlArbiter`、`ControlSessionManager`、`FrameMeta`、`FramePool` 不属于公共。
5. **第三方依赖边界**：`<rtc/rtc.hpp>`、RKNN/MPP/RGA/ALSA/Opus 等头只出现在 `.cpp` 或私有实现头；公共头使用前置声明或不透明指针。libdatachannel 缺失时主机必须仍能构建无 WebRTC 能力版本，不得让控制/AV 核心库编译失败。
6. **include 路径镜像目录**：新代码使用 `#include "robot_webrtc/av/capture/v4l2_capture.hpp"` 这类路径，不再新增平铺的 `robot_webrtc/foo.hpp`。
7. **命名空间与目录一致**：`robot_webrtc::common`、`robot_webrtc::av`、`robot_webrtc::control`。不再向顶层 `robot_webrtc` 增加跨层符号；迁移时旧符号一次性改到对应子命名空间。

## 5. 节点壳与协作者

节点类只负责：声明/加载参数、创建 ROS 发布/订阅/定时器/action client、持有并接线协作者、启动/停止生命周期、启动日志。以下内容不得写在节点类里：JSON/协议解析、仲裁状态机、信令状态机、session/角色判断、Nav2 取消握手细节、遥测字符串构造、诊断键构造、采集/发布线程循环。

### AV 节点（`robot_webrtc_av`）

- `av/node/av_node`：参数、发布器、定时器、生命周期和协作者接线。
- `av/node/capture_runtime`：capture 线程循环、`pipeline_->poll`、watchdog、周期统计日志（当前都在 `AvNode::capture_loop`）。
- `av/node/debug_publisher`：`DebugTap::take`、NV12→RGB8、`image_raw` / `camera_info` 发布、限速。
- `av/node/diagnostics_publisher`：`/diagnostics` 键值构造与发布（当前占 `AvNode` 一大段）。
- 后续 `eis`、`encode`、`perception`、`audio`、`transport` 各归 `av/` 下；对应 ROS 适配器放 `av/node/`，核心算法库放 `av/` 对应模块。`av/audio/` 已落地票 10：ALSA 采集/播放/mixer、Opus、WebRTC APM、PTT/静音/音量与半双工策略、诊断/状态 JSON 都在 ROS-free 核心；节点仅声明 `AudioConfig` 默认值参数、管理启停、发布 `/diagnostics` 的 `audio.*` 与 `/robot_webrtc/audio_state`，并通过 `AudioControlPort` 把 `av-control` 的 `audio_control` 接到管线。`av/perception/` 已落地票 19/20：`PerceptionStage` 调度/双模型 WorkerPool/降级梯级，以及 `PerceptionProcessor`（seg decode、ByteTrack、深度解码、metric3d 后处理、2D/3D 融合、发布时位姿补偿、`av-perception` 编解码）；节点 sink 负责 TF 位姿查询与 `webrtc_->submit_perception()`，核心后处理与诊断（`perception_processor_diagnostics_fields`）保持 ROS-free，AV WebRTC 以 latest-only 二进制通道发送。

### Data/控制节点（`robot_webrtc_data`）

- `control/node/control_node`：参数、ROS 发布/订阅/定时器、协作者接线、生命周期。
- `control/node/signaling_bridge`：信令连接、offer/answer/candidate 往返、session 注册/注销。
- `control/node/rtc_bridge`：drain `WebRtcDataSession` 的消息/relay、通道分流、motion 到达时间戳。
- `control/node/nav_cancel_gate`：Nav2 两个 action client、取消请求与状态跟踪、超时转 SAFE_STOP。
- `control/node/estop_monitor`：本地/网关 E-stop 来源合并。
- `control/node/telemetry_publisher`：`TelemetrySnapshot` 构造与周期发布。
- `control/node/control_runtime`：tick 顺序（drain → E-stop → tick → publish selected/aux/startup zero），保持单一写者约束。
- `control/telemetry/telemetry` 只放纯数据与 JSON 序列化；`control/protocol/control_protocol` 去掉 `LatencyStats` / `TelemetrySnapshot`，并解除对 `control_arbiter.hpp` 的依赖（当前仅因 `TelemetrySnapshot` 里的 `AuthorityMode` 而依赖 arbiter）。
- 后续 Web 目标点/巡航点（`nav_goal_service`）和地图快照（`map_snapshot`）放 `control/nav2/`、`control/telemetry/`；ROS action/topic 接线放 `control/node/`。

### 公共层

- `common/json`、`common/time`、`common/auth`、`common/transport`、`common/metrics`、`common/capabilities`。
- `common/transport` 是唯一放 libdatachannel 依赖边界的地方；AV/Data 的传输适配器依赖它，但不把第三方头暴露到自己的公共 API。

### 线程与状态所有权

- 节点线程 + 定时器拥有 arbiter/session/遥控状态；libdatachannel 回调只能入队，不能直接改仲裁状态（现有 `WebRtcDataSession` 的 drain 模式保持）。
- AV capture 线程拥有采集设备与 pipeline 调用；不得阻塞在发布、编码或 AI 上；调试发布线程只消费 `DebugTap`。
- 新增共享状态必须说明 owner、锁和队列边界。默认不启用多线程 executor；如确需多线程回调组，先在设计/票里说明并补并发测试。
- 所有时间函数通过 `NowFn`/`ClockFns` 或显式参数注入，方便测试；不在核心逻辑内部调用真实时钟。

## 6. 文件与命名规范

- 目录、文件、函数、变量使用 `snake_case`；类/结构体使用 `PascalCase`；常量使用 `kFoo`；成员变量尾下划线；枚举值使用 `kFoo`（与现有代码一致）。
- 一个文件一个主要职责；文件与主体类同名。节点类放在头文件；`src/main/*_main.cpp` 只包含 `main()` 和节点构造/`rclcpp::spin`。
- 头文件使用 `#pragma once`；公共头文件保持最小 include，把实现细节留在 `.cpp`。
- 非必要不引入新的第三方库。JSON 使用现有 `common/json`；若替换（例如引入 nlohmann/json）必须单独开票，保持 wire 兼容并补边界/畸形输入测试。
- 保持现有 ament lint（cpplint/uncrustify/cppcheck/copyright/flake8 等）通过；编译选项维持 `-Wall -Wextra`，C++17。不要为了赶功能关闭 lint 或降低警告等级。
- 错误处理：回调边界不抛异常；公共逻辑使用返回码/`bool`/错误字符串；安全相关参数非法时启动失败或明确降级，不能静默夹紧到危险值。高频日志必须节流并带计数。

## 7. 参数与配置

- 按节点拆 `config/robot_webrtc_av.yaml` 和 `config/robot_webrtc_data.yaml`，各自只含对应节点的 `ros__parameters`。
- 每个节点定义一个 `Config`/参数结构体作为**唯一默认值来源**；`declare_parameter` 从该默认值出发；YAML 只覆盖；启动时做范围/组合校验并打印/上报。禁止在成员初始化、`declare_parameter`、YAML 三处重复默认值。
- 安全参数（限速、方向、租约、E-stop 相关）非法时 fail closed 或明确拒绝启动；调参类参数可告警后回退默认值，但必须有日志。
- 不得在仓库提交密钥/证书；`jwt_secret`、`signaling_secret` 等经部署配置注入。
- 保持 `config/robot_webrtc.yaml` 的启动兼容性：迁移期可暂时保留该聚合文件作为兼容入口，但**不得在其上新增参数**；目标状态以两个节点 YAML 为准，兼容文件在迁移收口时删除或降级为仅说明的占位。

## 8. 构建目标与可选依赖

- CMake 目标建议固定为：`robot_webrtc_common`（纯工具）、`robot_webrtc_transport`（信令/WebRTC 基础，可选第三方）、`robot_webrtc_av_core`、`robot_webrtc_av_webrtc`（AV 视频 WebRTC 会话/桥接/frame_meta，ROS-free，链接 transport 与 av_core，libdatachannel 仅经 transport 引入）、`robot_webrtc_control_core`、`robot_webrtc_av_node`、`robot_webrtc_control_node`，以及只含 main 的 `robot_webrtc_av`、`robot_webrtc_data` 可执行文件。测试按层链接对应库，不再为测试直接重编译节点源文件。
- 用 `cmake/robot_webrtc.cmake` 提供统一的加库/加测试辅助，减少当前 15 段重复的 `ament_add_gtest` 代码。
- 可选依赖只在确实使用它的目标上探测/链接：RKNN/MPP/RGA/ALSA/Opus/OpenCV/FFmpeg 归属 AV 目标；libdatachannel/OpenSSL 归属 `transport` 目标；缺少依赖时对应能力缺失并在启动日志/诊断中报告，不阻断无关功能构建。
- 第三方依赖安装前缀必须持久化，不能放在会被清理的 `/tmp`：x86 开发环境使用项目本地 `deps/libdatachannel/<arch>/`，由 `tools/deps/install_libdatachannel.sh` 构建/安装，`robot_webrtc` 的 CMake 通过 `ROBOT_WEBRTC_DEPS_DIR` 自动查找；板端优先复用 `/home/cat/local`。依赖二进制与构建产物不入库（见 `deps/.gitignore`），安装脚本与 `deps/README.md` 入库；当前 libdatachannel 尚未实现真正的“缺库可构建”隔离，按后续阶段补齐。
- 安装项保持：两个可执行文件到 `lib/robot_webrtc`；头文件按 `include/robot_webrtc/...` 安装；launch/config 到 `share/robot_webrtc`；生成的 `features.hpp` 随公共头安装。
- 板端与主机都要能构建：新增硬件依赖必须带 `ROBOT_WEBRTC_HAVE_*` 编译期开关或清晰的条件构建，不要破坏 x86 开发环境。

### 8.1 同步代码到板端（`tools/sync_code_to_board.sh`）

- 分工以 [开发、板端验证与 GPU 训练环境](DEVELOPMENT-ENVIRONMENTS.md) 为准：**所有代码在本机编写，RK3588（LubanCat-5，`cat@192.168.188.6`）负责同步后的编译/测试/上板验收，GPU（`lj@192.168.188.2`）负责模型训练等实验。** 板端同步统一走 `tools/sync_code_to_board.sh`（rsync over SSH），不在板端单独开发，不用 base64/逐文件 scp 上传源码；凭据不写入仓库。
- 脚本在本机仓库根目录执行，把四块内容同步到板端隔离工作区（默认 `/home/cat/work/robot-webrtc`，可用 `ROBOT_BOARD_WORKSPACE` 覆盖）：`app/src/robot_webrtc/` → `src/robot_webrtc/`、`web/` → `web/`、`tools/webrtc/` → `tools/webrtc/`（验收驱动、感知/媒体夹具、结果 JSON、基准工具）、`deploy/board/` → `deploy/board/`（systemd 单元、包装脚本与部署门禁，票 22）。worktree、`.scratch/`、Git 元数据和其他包不在同步范围；新增板端包时先扩展工具。
- 默认流程在同步后解包板端音频开发包、用 Jazzy 构建 `robot_webrtc` 并运行音频/能力 gtest；`--sync-only` 只同步代码（改 `web/` 或 `tools/webrtc/` 验收脚本时使用）。`ROBOT_WEBRTC_AUDIO_SOAK_SECONDS=600` 追加 10 分钟 ALSA 浸泡（只验证播放流与管线稳定，不验证可听输出）。
- 工作区由 `.dsh-robot-webrtc-workspace`（v2）标记，拒绝覆盖未标记目录；SSH 默认使用本机已配置的 `~/.ssh/robot_can_gateway_lubancat_ed25519`（2026-12-27 已验证 `--sync-only` 免密成功；`ROBOT_BOARD_HOST`/`ROBOT_BOARD_USER`/`ROBOT_BOARD_KEY` 可覆盖）；板端 libdatachannel 复用 `/home/cat/local`。GPU 使用独立的 `~/.ssh/robot_gpu_ai3090_ed25519`，具体命令见[环境约定的 SSH 用法](DEVELOPMENT-ENVIRONMENTS.md)。
- 板端验收脚本（如 `tools/webrtc/ticket17/console_acceptance.py`）通过共享模块 `tools/webrtc/common/cdp_console.py` 走 Chromium CDP；从板端同步后的仓库路径运行即可，不要单独拷贝到 `/tmp` 拼装。

## 9. 测试规范

- 目录镜像源码：`test/unit/common/`、`test/unit/av/`、`test/unit/control/`、`test/integration/av_node/`、`test/integration/data_node/`、`test/launch/`。
- 单元测试不启动 ROS，测试纯逻辑；节点/launch 测试用真实 `rclcpp` 或 `launch_testing`，验证 topic 名、参数是否生效、QoS/transient_local、生命周期和停机。
- 现有测试继续保留并随文件搬迁：`test_data_node_topics`、`test_data_channel_loopback` 归 integration；其余控制/采集模块测试归 unit。
- 必须补：AV 节点级集成测试（至少参数/发布器启动、`capture_enabled=false`、诊断/调试按需发布）；`test_json_object`（畸形输入、深度/字段数/对象大小上限）；launch/config 冒烟测试；配置默认值/参数校验测试。
- 用注入时钟和确定性队列替代固定 `sleep`；集成测试的超时必须有界且失败信息可诊断。安全相关状态机测试覆盖过期、乱序、超时、畸形、边界输入。
- 硬件能力、实时性和板端性能不能由主机单测替代；结果写入对应票的 `research/` 或 `tools/` 证据目录，不在单测里伪造“通过”。

## 10. 新增模块的标准步骤

1. 确认属于 `common` / `av` / `control` / 节点适配层中的哪一层；跨层需求先检查是否应放 `common`。
2. 在 `include/robot_webrtc/<layer>/<domain>/` 定义接口头，只暴露本层需要的类型；不 include 其他层的头，不暴露第三方类型。
3. 在 `src/<layer>/<domain>/` 实现；ROS 相关代码只放 `*/node/`。
4. 写同层单元测试；若新增 topic/action/参数，再写 integration/launch 测试。
5. 在 CMake 中把源文件加入对应目标；更新可选依赖探测和 `features.hpp`（如需要）。
6. 若新增参数，更新对应节点的 `Config` 默认值、YAML 示例和启动校验。
7. 更新本手册的路径/归属（如新增目录或改变边界）；如行为或契约变化，同步总规格和对应实施票。
8. 提交前按第 13 节清单自查。

## 11. 配置、launch 与部署兼容

- `launch/robot_webrtc.launch.py` 保持现有 `use_av` / `use_data` / `robot_id` 参数和节点名；内部改为 include `av.launch.py` / `data.launch.py`，两个子 launch 各自加载对应 YAML。
- 不改变 systemd 单元名、可执行文件名、安装目录和 `current` 软链语义；部署脚本只引用可执行文件和 launch 入口。
- 调试/验收 topic 的命名保持现有约定；新增调试 topic 需在总规格或对应票中登记，默认按需发布且限速。

## 12. 迁移顺序

迁移必须在独立的重构票/提交中进行，不和功能变更混在一起：

1. **基线冻结**：记录当前 `colcon test` 结果、可执行文件/节点/topic 契约和 `config/robot_webrtc.yaml` 字段。
2. **仅搬迁（不改行为）**：按第 3 节移动文件，引入 `common/`、`av/`、`control/` 子目录和子命名空间，拆分 CMake 目标，测试目录镜像源码；保持 topic/参数/消息完全不变，全部测试通过。
3. **拆节点壳**：先 AV（提取 capture_runtime/debug_publisher/diagnostics_publisher，并补 AV 节点测试），再 Data（提取 signaling_bridge/rtc_bridge/nav_cancel_gate/estop_monitor/telemetry_publisher/control_runtime）；每个提交的行为等价、测试通过。
4. **接入新模块**：EIS、MPP、RKNN、音频、AV WebRTC、遥测/地图按票直接落到目标目录，不再向旧平铺文件加逻辑。
5. **收口**：删除旧路径/兼容 shim（如保留，标 deprecation 并给出删除条件）；更新 README、本手册和总规格。

每一步验收都要求：`robot_webrtc_av` 和 `robot_webrtc_data` 可构建；现有测试和新增测试通过；没有 `av/` 与 `control/` 的交叉 include；没有 ROS 类型进入 core 库；没有公共头暴露第三方可选依赖。

## 13. 评审清单

- [ ] 文件在正确层/目录；include 只沿允许方向；没有跨层 include。
- [ ] core 库不依赖 ROS；节点类不包含业务逻辑/协议状态机/线程循环。
- [ ] 没有把第三方可选依赖头带进公共头；缺依赖时构建路径明确。
- [ ] 参数默认值只有一个来源，并有范围/组合校验；安全参数 fail closed。
- [ ] 新模块有单元测试；新 topic/action/参数有 integration 或 launch 测试；没有引入新的固定 sleep 脆弱性。
- [ ] 时钟、线程、队列边界明确；不阻塞采集/编码/控制主路径。
- [ ] CMake 目标归属正确；测试按层链接，没有重复编译节点源。
- [ ] 外部契约（可执行文件名、节点名、topic、消息、YAML 字段）保持不变；若必须变更，先更新总规格和票。
- [ ] 新增/改变目录归属时已更新本手册；README 与总规格引用一致。

## 14. 文档维护

本手册由 `robot_webrtc` 的实施和维护共同维护。总规格在 [robot_webrtc 原生音视频与感知全链路规格](../../.scratch/robot-webrtc-spec/spec.md) 的 Implementation Decisions 中引用本手册；后续实现票和评审以本手册为工程规范。允许为避免歧义做不改变分层边界的微调（例如文件拆分、命名细节、辅助脚本位置），但应在本手册留一行版本记录；涉及架构边界、外部契约或行为的变化必须回到总规格和相关实施票决策。

## 变更记录

- 2026-12-29：票 23 退场与部署收口：AV 节点新增 `calibration_mode` / `calibration_file` 参数与 `/robot_webrtc/av/imu_debug` 调试话题（仅标定模式），增加 `device_lock_file` 独占锁防止运行时/标定同时占用相机/IMU；`av/eis/eis_calibration.*` 改用 yaml-cpp 同时解析 `robot-calibration-v1` YAML 与旧版 JSON 记录；Data `telemetry-state.health` 新增 `calibration_version`；新增 `app/src/robot_calibration` 标定包；删除旧相机/AI 运行时包与旧检测资产；bringup 增加 `use_webrtc`/`use_av`/`use_data`，仿真不启动 AV；`deploy/board` 新增版本化安装/回滚脚本与 udev 规则，`deploy/vps` 增加镜像标签发布/回滚脚本。
- 2026-12-29：票 22 新增 `common/fallback/degradation.*` 统一阶段状态/降级原因/30 s 探测与指数退避/健康窗口回切/人工保持-重试；`av/capture/v4l2_capture.*` 增加 V4L2 MMAP+CPU 拷贝兜底；`av/encode/x264_video_encoder.cpp` 增加 FFmpeg libx264 软件编码与 `EncodeStage` 主/备切换（探测用主路径原始帧与配置几何）；`EisStage`/`AudioPipeline`/`PerceptionStage`/`VideoScaler` 接入人工保持/重试与回切；AV 诊断新增 `degrade.*` 字段与 `capture.mode`/`isp.*`/`encode.scaler_*`，Data `telemetry-state` 升到 schema v2（结构化 `degraded_reason[]` 与 `services.{capture,isp,rga,eis,mpp,rknn,audio,webrtc}`，兼容读取 v1）；`control` 通道新增 `media_action_request/result` 与 `/robot_webrtc/av/degradation_command`；Web 状态面板显示降级详情并提供保持/重试/恢复自动按钮；新增 `deploy/board/` systemd 双服务、包装脚本与 `check_ffmpeg_libx264.sh` 部署门禁，同步脚本纳入 `deploy/board/`。
- 2026-12-28：票 21 扩展 `av/webrtc/media_stats`（最近 5 s 窗口的 `send`/`send_queue`、30 帧紧凑帧表、浏览器 e2e 样本窗口；`observe_video_frame` 改收 `VideoFrameDetail` 值对象）与 `av_control_protocol`（`e2eMs/e2eSamples`、`schema_version`、AI 全分段 p50/p95/p99、`frames`，只有新增 `e2eSamples` 算观测）；新增 ROS-free `av/webrtc/ai_branch_metrics.*` 将 PerceptionStage/Processor 真实分段与各自窗口实际 count 映射到 `media_stats.ai`，`av_node` 只调用映射函数；Web 新增纯逻辑 `web/latency-panel.js`（时延面板颜色提示与 AI 分段显示）、`media-observation.js` 的 rVFC RTP 反算与样本汇总，`perception.js` 直接由 rVFC `rtpTimestamp` 计算 `Δ_align`；`tools/webrtc/latency/physical_compare.py` 提供 240 fps 物理对照分析器（实拍数据因板端/本机无相机未取得）。
- 2026-12-27：新增 [开发、板端验证与 GPU 训练环境](DEVELOPMENT-ENVIRONMENTS.md)，明确本机是唯一代码编写处、RK3588 通过同步脚本编译验证、GPU 承载模型训练；补充 worktree 不同步及工单回退口径，8.1 节由旧 VMware 表述改为本机入口。随后配置板端/GPU 两把专用 SSH 密钥，记录路径、指纹与用法并验证免密和板端 `--sync-only`。
- 2026-12-26：明确板端代码同步只走 `tools/sync_code_to_board.sh`（原 `sync_build_robot_webrtc.sh`，改名并覆盖 `web/` 与 `tools/webrtc/`，新增 `--sync-only`、默认工作区 `/home/cat/work/robot-webrtc`）；在 8.1 节写明同步范围、选项、SSH 与工作区标记约定。

- 2026-12-23：第一版。确定单包 `common/`、`av/`、`control/` 分层，薄节点壳，ROS-free 核心库，按节点拆配置，迁移顺序与评审清单；同步在总规格和地图登记。
- 2026-12-23：基础分层迁移完成（commit `2ea0118`）：目录/命名空间/CMake target/混合头拆分/测试路径已落地；节点拆分、配置拆分和可选依赖隔离留待后续阶段。
- 2026-12-23：票 08 在 `av/eis/` 落地 IMU 直读、标定解析、稳定器、旁路控制器、GLES warp 后端与 `EisStage`（含 ROS-free 诊断格式化）；AV 节点把采集→EIS→稳定帧消费者/调试 tap 接起来；EIS 默认值集中在 `EisStageConfig`，未改动兼容聚合 YAML 与 launch（按节点 YAML 拆分留待独立迁移提交）。
- 2026-12-24：票 09 在 `av/encode/` 落地 `VideoEncoder` 接口、MPP Constrained Baseline 后端（DMA-BUF 导入 + 拷贝兜底）、`EncodedFrameQueue` 有界发送队列与 `EncodeStage` 异步编码阶段；AV 节点把编码注册为 `EisStage` 稳定帧消费者并输出 `encode.*` 诊断；默认值集中在 `EncodeStageConfig`/`VideoEncoderConfig`，兼容聚合 YAML 未新增参数。
- 2026-12-24：票 11 在 `av/webrtc/` 落地 AV PeerConnection/H.264 视频 track/`av-control`/观众上限与 IDR/RTP-SOF 时间戳/frame_meta 环形缓冲（含 Web ES module）与 ICE restart 完整重建回退；新增 `robot_webrtc_av_webrtc` 目标；AV 节点通过 `AvWebRtcRuntime` 接入 `SignalingClient`（endpoint=av）、`/tf`+`/tf_static` 位姿查询（tf2_ros/tf2_msgs）与 `av_webrtc_diagnostics` 的 `webrtc.*` 诊断；参数默认值单点在 `AvWebRtcRuntimeConfig` 并由 `validate_av_webrtc_runtime_config` 校验；`media_config` 延迟到编码器应用后才回 ack，几何变更在票 12 缩放接入前明确拒绝；可执行文件名/节点名/topic 不变，兼容聚合 YAML 未新增参数。
- 2026-12-24（票 19 后续）：WP0 发现 `rknn_dup_context` 与零拷贝 native 输出组合下 dup context 不写 native 输出，`PerceptionStageConfig::dup_context` 默认改为 false（每 worker 独立 load）；板端 librga 2.2.0 的 RGB888 fd `imfill` 返回 EINVAL，letterbox 灰边改为源几何变化时 CPU 预填输入 mem + `rknn_mem_sync(TO_DEVICE)`，RGA 只写内矩形。
- 2026-12-26：票 20 在 `av/perception/` 落地 `PerceptionProcessor`（seg_decode/byte_track/depth_decode/perception_postprocess/perception_compensation/av_perception_codec/perception_types），AV 节点 sink 接入 TF 两时刻位姿与 `av-perception` 发布；`av/webrtc/` 新增 `av-perception` latest-only 二进制通道；`av/node/av_node.cpp` 新增 `perception_fx/fy/cx/cy`、`perception_grid_scale`、`perception_publish_masks`、`perception_max_objects` 参数（默认值单点在 `PerceptionProcessorConfig`，非法值告警回退）；joiner/control 线程改落 A76 核 5 以承载后处理，workers 保持 `4,5,6,7`；离线 fixture 生产一致性工具在 `tools/perception/`，板端系统冒烟在 `tools/npu/yolo26/`。
- 2026-12-24：票 19 在 `av/perception/` 落地 `PerceptionStage`（inbox → stride dispatcher → AI 自有有界帧环 → 每模型独立 WorkerPool/RKNN context（RGA letterbox/stretch 直写输入 mem）→ 同帧 join → TTL/sink）与 10→5→关深度→停 AI 降级梯级、RGA 并发门、核心掩码解析、`perception.*` 诊断；新增 `test_frame_ring`、`test_degradation_ladder`、`test_perception_stage`。为隔离 AI 背压，AI 的帧环拷贝 NV12（不长期持有 EIS/capture lease），AV 节点采集池默认 4→8、EIS 输出池 3→6（上限 16）；公共头不暴露 RKNN/RGA 类型，`rknn_model.cpp` 仅在 RKNN+RGA 可用时编译真实后端。`av-perception` 发布、后处理与融合仍归票 20。
- 2026-12-24：票 14 在 `control/telemetry/` 落地 `telemetry_state`（10 Hz JSON、seq、1 Hz health、≤16 KB 截断）、`board_health`（/proc、/sys 采样）与 `map_snapshot`（PNG/raw_u8、32 KB 分块、版本重组与缓存清理），`control/node/telemetry_publisher` 汇总 ROS 输入；Data 节点新增 `telemetry-state`/`telemetry-map` DataChannel、TF map 位姿与地图/健康订阅；默认值集中在 `TelemetryPublisherConfig`，兼容聚合 YAML 未新增参数。
- 2026-12-24：票 15 在 `control/nav2/nav_goal_tracker` 落地 Web/RViz Nav2 目标跟踪与强制退役策略（纯状态、ROS-free），`control/node/nav_goal_service` 负责两个 Nav2 action client 的目标派发/反馈/取消与当前索引回显，`control/protocol` 增加 `nav_goal_request`/`nav_cancel_request` 解析与结果配对，`control/session` 增加角色/状态/忙碌门控与延迟配对；默认值集中在 `NavGoalServiceConfig`，兼容聚合 YAML 未新增参数。
- 2026-12-25：票 12 在 `av/webrtc/` 落地 `adaptive_quality`（五档弱网控制器）、`media_stats`（线程安全媒体统计聚合）、`rtp_sync`（90/48 kHz RTP 与 NTP 换算）及私有 `av_media_handlers.hpp`（自定义 RTCP SR reporter 与 RTP/RTCP 计数），`av_control_protocol` 增加 ping/pong、e2e_report 全字段、media_stats 与 quality_level JSON；`av/encode/video_scaler` 增加 RGA/CPU NV12 缩放并接入 `EncodeStage`；`AvWebRtcSession` 增加同一 AV PeerConnection 的 Opus 音频轨（双向）、`AudioPacketPort` 接入与 1 Hz 媒体统计广播；`AvWebRtcBridge` 增加主操作员（`/robot_webrtc/control_state` active_controller 或最早 operator）驱动、手动配置重置基线、缩放重配与媒体统计/诊断；`web/media-observation.js` 增加时钟偏移/音频 e2e 辅助；AV 节点新增 `adaptive_quality_enabled` 参数与 control_state 订阅；修复 `SignalingClient` 在 WebSocket 打开后未发 `hello` 的问题。
- 2026-12-24：票 10 在 `av/audio/` 落地 ALSA 双向 48 kHz（hw:0,0 → plughw:0,0 回退、20/80 ms、预填充、xrun recover/reopen）、Opus 20 ms 32 kbps、WebRTC APM AEC/NS/AGC、PTT/半双工/静音/音量、`/robot_webrtc/audio_state` 与 `audio.*` 诊断；新增 `robot_webrtc_av_core` 可选依赖探测 `OPUS`/`WEBRTC_APM` 与 `ROBOT_WEBRTC_AUDIO_DEPS_DIR`；`av_webrtc` 的 `av-control` 增加 `audio_control` 与 `media_state.audio`（仅 operator/admin）；兼容聚合 YAML 未新增参数。
