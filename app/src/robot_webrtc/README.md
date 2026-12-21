# robot_webrtc

`robot_webrtc` 是 WebRTC AV/Data 两个 ROS 2 可执行文件的单包。票 07 实现了 AV 采集、帧租约与按需调试输出：

- `robot_webrtc_av`：V4L2/ISP NV12 DMA-BUF 采集（`V4L2CaptureDevice` + `CapturePipeline`），有界 `FramePool` 与 `FrameLease` 引用计数，500 ms 租约 watchdog，按需限速的 `image_raw` / `camera_info` 调试输出与 1 Hz `/diagnostics`；
- `robot_webrtc_data`：Data 节点入口（骨架）；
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

## 构建与测试

```bash
colcon build --base-paths app/src --packages-select robot_webrtc
source install/setup.bash
ros2 launch robot_webrtc robot_webrtc.launch.py use_av:=true use_data:=true robot_id:=robot
colcon test --base-paths app/src --packages-select robot_webrtc
```

本机（x86 开发环境）缺少 RKNN/MPP/RGA/Opus/libdatachannel 时构建仍会通过，启动日志会把缺失项标成 `missing`；没有 `/dev/video11` 时采集状态报告为不可用（`capture_enabled:=false` 可显式关闭采集）。

单元测试覆盖 `FrameMeta`、`FramePool`（引用计数、watchdog、隔离、优先级与 18,000 帧无泄漏）、`CapturePipeline`（节拍、慢消费者不阻塞、池耗尽）、`DebugTap` 与 NV12→RGB8 转换；板端验证记录见票 07。

## VPS 信令与 Web 开发栈

`deploy/vps/` 提供 Docker Compose 开发栈，部署与验证命令见 `deploy/vps/README.md`；控制台静态资源位于仓库根 `web/`，由 Caddy 同源提供 HTTPS/WSS。
