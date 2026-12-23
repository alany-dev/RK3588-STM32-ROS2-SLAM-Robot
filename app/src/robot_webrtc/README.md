# robot_webrtc

`robot_webrtc` 是 WebRTC AV/Data 两个 ROS 2 可执行文件的单包。**代码分层、目录归属、节点壳边界、构建/测试约束见 [robot_webrtc 开发手册](../../../docs/development/robot_webrtc-development-manual.md)**。

2026-12-23 已完成基础分层迁移：头文件和源文件按 `common/`、`av/`、`control/` 子目录组织，命名空间对应 `robot_webrtc::common`、`::av`、`::control`，测试按 `unit/common|av|control` 与 `integration/data_node` 归位；AV/Data 节点壳拆分、按节点拆配置和 launch 子文件按手册后续阶段继续。

票 07 实现了 AV 采集、帧租约与按需调试输出：

- `robot_webrtc_av`：V4L2/ISP NV12 DMA-BUF 采集（`V4L2CaptureDevice` + `CapturePipeline`），有界 `FramePool` 与 `FrameLease` 引用计数，500 ms 租约 watchdog，按需限速的 `image_raw` / `camera_info` 调试输出与 1 Hz `/diagnostics`；
- `robot_webrtc_data`：Data 节点，承载控制面（WebRTC control/motion DataChannel、信号连接、控制仲裁与 E-stop 安全链），详见下文「控制面与仲裁（票 13）」；
- `launch/robot_webrtc.launch.py`：`use_av` / `use_data` / `robot_id` 参数；
- `config/robot_webrtc.yaml`：节点参数（`video_device`、`width`、`height`、`max_fps`、`num_buffers`、`watchdog_timeout_ms`、`image_publish_fps`、`image_topic`、`camera_info_topic` 等）；
- CMake 构建时探测 RKNN、MPP、RGA、ALSA、Opus、libdatachannel、OpenCV、FFmpeg 可选依赖，
  编译期结果写入 `robot_webrtc/features.hpp`，节点启动日志会打印可用性汇总。

## 采集与帧租约（票 07）

- 采集路径：`/dev/video11`（`rkisp_mainpath`）1920x1080 NV12，`V4L2_MEMORY_DMABUF` + `/dev/dma_heap/cma` 4 buffer，stride 取自 `S_FMT`，缓冲按 `ALIGN(height, 16)` 分配；`DQBUF` 的 `sequence` 与 `CLOCK_MONOTONIC` SOF 时间戳写入 `FrameMeta`，`ros_stamp_ns = capture_ts_mono_ns + 时钟偏移`（31 样本中位数估计，每秒刷新）。
- 帧元数据：`FrameMeta` 携带 `frame_id`、`sequence`、SOF/ROS 时间戳、宽高/stride/format/uv_offset/buffer_bytes、裁剪矩形、EIS 变换与有效性、相机型号/标定版本以及各阶段时间戳。
- 缓冲池与租约：`FramePool` 有界，槽位状态 `free / driver_owned / capture_owned / leased / releasing / quarantined`；`FrameLease` 拷贝共享同一持有计数，`retain()` 为消费者增加独立持有；最后一个持有释放后由释放回调把 buffer 重新 `QBUF` 给驱动。
- 慢消费者隔离：消费者必须 `retain()` 且不得阻塞采集。池压力下低优先级消费者（AI、调试）先被拒绝并计数；持有超过 `watchdog_timeout_ms`（默认 500 ms）时 watchdog 标记消费者不健康、把对应槽位隔离（quarantined，永不复用）并发出 WARN 日志与计数，恢复前该消费者不再获得新租约。
- 池耗尽策略：`high_priority_reserve` 为高优先级消费者保留缓冲；`acquire_exhausted`、`acquire_dropped_low_priority`、`begin_busy`、`skipped_unhealthy`、`overdue_leases`、`slots_quarantined` 等计数全部进入 `/diagnostics`。
- 调试输出：`/robot_webrtc/av/image_raw`（`sensor_msgs/Image`，rgb8，NV12 经 CPU 转换）与 `/robot_webrtc/av/camera_info`（`sensor_msgs/CameraInfo`）只在存在订阅者时发布，并按 `image_publish_fps` 限速；无订阅者时不做转换、不拷贝，主链路保持零拷贝。CPU 读取 DMA-BUF 前使用 `DMA_BUF_IOCTL_SYNC`。
- 诊断：`/diagnostics` 以 1 Hz 发布 `robot_webrtc_av` 状态与采集/池/消费者/调试/帧元数据键值；`capture_enabled:=false` 或无相机设备时节点仍可启动并报告状态。

## 控制面与仲裁（票 13）

浏览器不直接写底盘。Nav2、浏览器和本机保护各自提出意图，只有 `robot_webrtc_data` 里的仲裁器决定谁在驱动，输出永远经过 E-stop 闸门。

### 控制路径

```text
controller_server --/cmd_vel_nav-->┐
                                   ├─ ControlArbiter（AUTO / 接管中 / REMOTE / SAFE_STOP）
浏览器 motion 帧 ------------------>┘        │
                                             ▼
                                     /cmd_vel_selected  （每 tick 发布，唯一上游写者）
                                             │
                               velocity_smoother（加减速限幅，输出 /cmd_vel_smoothed）
                                             │
                               collision_monitor（障碍停车）
                                             │
                                         /cmd_vel  ──> can_gateway ──> STM32
```

- 输入：Nav2 的 `/cmd_vel_nav`；浏览器侧 control 通道上的可靠 JSON 事件（`auth` / `takeover` / `release` / `recover` / `estop` / `rearm` / `force_release` / `status`）与 motion 通道上 36 字节小端 motion 帧；`/odom`；`/diagnostics` 里 can_gateway 上报的 `Emergency Stop`。
- 输出：`/cmd_vel_selected`（50 Hz 发布，含零速度）、`/emergency_stop`、`/gimbal_cmd`、`/steer_cmd`，以及遥测 `/robot_webrtc/control_state`（`std_msgs/String`，JSON，transient_local，后加入的订阅者立刻拿到当前状态）。遥测里的 `control_latency_ms_p95` 是 motion 帧在 DataChannel 回调打点（到达）到 `/cmd_vel_selected` 发布的 p95，`arbiter_latency_ms_p95` 是同一批帧从 tick 交给仲裁器到发布的 p95；两个窗口都只由被接受的浏览器 motion 帧喂样，Nav2 命令不计入。
- 单一写者：`/cmd_vel` 只由 collision_monitor 写，`/cmd_vel_selected` 只由本节点写。上游 `nav2_bringup` 把 controller_server 的输出和 velocity_smoother 的输入 remap 成同一个名字 `cmd_vel_nav`，父 launch 没有缝隙插进仲裁器；`robot_bringup/launch/nav2_navigation_launch.py` 是随仓库维护的 nav2 `navigation_launch.py` 副本，只把 smoother 的输入改指 `/cmd_vel_selected`，其余 remap 与上游一致。`robot_bringup/launch/navigation.launch.py` 不再 include `nav2_bringup/bringup_launch.py`（它会拉回上游那份 navigation launch），而是照它的顺序自己启动 `nav2_container`、localization 与这份 navigation，并去掉 docking_server（它绕开仲裁器直接写 smoother 输入，本机也没有对接坞站）。两个端点名可用参数 `nav_command_topic` / `selected_command_topic` 覆盖。

### 状态与安全

- 开机即 armed（`motion_armed=true`）：只有安全事件会把它关掉，arming 不会跨事件自动恢复。E-stop 锁定后必须 `rearm` 才能再次驱动。
- `SAFE_STOP` 是唯一允许输出的零速度状态：导航超时（`nav_command_timeout_ms`）、租约过期（`lease_ms`）、deadman 松开、连接断开、`force_release` 都落到这里。
- E-stop 独立于仲裁状态：浏览器 `estop` 事件、物理按钮（can_gateway 的 `Emergency Stop` 诊断）任一命中即锁定，`/cmd_vel_selected` 立刻为零，`/emergency_stop` 置 true；解除锁定只清锁，不自动 rearm。E-stop 期间云台与转向仍可动。
- 接管：`takeover` → `WAITING_FOR_NAV2_CANCEL` → `REMOTE`（签发 `control_token`，此后 motion 帧必须带对 token、seq 单调、deadman 有效）。等待阶段对本机 Nav2 两个 action server（`navigate_to_pose`、`navigate_through_poses`）各发一次 `cancel_all_goals`：两个服务都答复且它们列出的每个 goal 都进入终态（`NavCancelTracker`）后闸门才开，同时要求速度与角速度低于 `stop_linear_mps` / `stop_angular_rps`。任一服务拒绝、请求失败，或超过 `nav_cancel_timeout_s` 仍未确认，都转 `SAFE_STOP`。没有 Nav2 的部署用 `nav2_actions_enabled:=false` 跳过这一步（两个端点名可用 `nav_to_pose_action` / `nav_through_poses_action` 覆盖）。

### 参数

`config/robot_webrtc.yaml` 的 `robot_webrtc_data` 段：`robot_id`、`streaming`（只有与信令 hub 配对的端点才打开 data 连接）、`signaling_url` / `signaling_device_id` / `signaling_secret`、`jwt_secret`、`allow_unverified_sessions`、`ice_servers`、`tick_period_s`、`telemetry_period_s`、`chassis_publish_period_s`，速度与限位（`max_linear_mps`、`max_angular_rps`、`max_steer_rad`、`wheelbase_m`、`gimbal_*_limit_deg`），以及仲裁时限（`lease_ms`、`nav_command_timeout_ms`、`nav_cancel_timeout_s`、`stop_linear_mps`、`stop_angular_rps`）和接管时的 Nav2 取消（`nav2_actions_enabled`、`nav_to_pose_action`、`nav_through_poses_action`）。`jwt_secret` 为空时每个控制会话都被拒绝。

## 构建与测试

```bash
colcon build --base-paths app/src --packages-select robot_webrtc
source install/setup.bash
ros2 launch robot_webrtc robot_webrtc.launch.py use_av:=true use_data:=true robot_id:=robot
colcon test --base-paths app/src --packages-select robot_webrtc
```

本机（x86 开发环境）缺少 RKNN/MPP/RGA/Opus/libdatachannel 时构建仍会通过，启动日志会把缺失项标成 `missing`；没有 `/dev/video11` 时采集状态报告为不可用（`capture_enabled:=false` 可显式关闭采集）。

单元测试覆盖 `FrameMeta`、`FramePool`（引用计数、watchdog、隔离、优先级与 18,000 帧无泄漏）、`CapturePipeline`（节拍、慢消费者不阻塞、池耗尽）、`DebugTap` 与 NV12→RGB8 转换；板端验证记录见票 07。

控制面由 `test_control_arbiter`（状态机、接管超时、租约与 deadman）、`test_nav_cancel_tracker`（双 action 取消闸门：拒绝/终态/超时）、`test_control_protocol`（事件解析与答复编码）、`test_control_session`（鉴权、角色、吊销）、`test_motion_frame`、`test_session_token`、`test_signaling_client`、`test_webrtc_data_session` 覆盖；`test_data_channel_loopback` 用真实 libdatachannel 在回环上跑通通道与 token 握手；`test_data_node_topics` 起真实节点验证 `/cmd_vel_selected`、`/robot_webrtc/control_state` 的命名、E-stop 闸门与遥测的 transient_local 送达。

## VPS 信令与 Web 开发栈

`deploy/vps/` 提供 Docker Compose 开发栈，部署与验证命令见 `deploy/vps/README.md`；控制台静态资源位于仓库根 `web/`，由 Caddy 同源提供 HTTPS/WSS。
