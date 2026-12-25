# robot_webrtc

`robot_webrtc` 是 WebRTC AV/Data 两个 ROS 2 可执行文件的单包。**代码分层、目录归属、节点壳边界、构建/测试约束见 [robot_webrtc 开发手册](../../../docs/development/robot_webrtc-development-manual.md)**。

2026-12-23 已完成基础分层迁移：头文件和源文件按 `common/`、`av/`、`control/` 子目录组织，命名空间对应 `robot_webrtc::common`、`::av`、`::control`，测试按 `unit/common|av|control` 与 `integration/data_node` 归位；AV/Data 节点壳拆分、按节点拆配置和 launch 子文件按手册后续阶段继续。

票 07 实现了 AV 采集、帧租约与按需调试输出：

- `robot_webrtc_av`：V4L2/ISP NV12 DMA-BUF 采集（`V4L2CaptureDevice` + `CapturePipeline`），有界 `FramePool` 与 `FrameLease` 引用计数，500 ms 租约 watchdog，按需限速的 `image_raw` / `camera_info` 调试输出与 1 Hz `/diagnostics`；
- `robot_webrtc_data`：Data 节点，承载控制面（WebRTC control/motion DataChannel、信号连接、控制仲裁与 E-stop 安全链），详见下文「控制面与仲裁（票 13）」；
- `launch/robot_webrtc.launch.py`：`use_av` / `use_data` / `robot_id` 参数；
- `config/robot_webrtc.yaml`：兼容参数入口（未新增 EIS 参数；按节点 YAML 拆分属于迁移工作）。EIS 参数默认值唯一定义在 `EisStageConfig`，暂可用 `--ros-args -p <name>:=<value>` 覆盖；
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

## EIS/IMU 稳定链路（票 08）

- **链路位置**：采集管线按高优先级把原始 `FrameLease` 交给 `EisStage`（`av/eis/eis_stage`）；worker 线程决定旁路或 GPU 变形，再扇出给稳定帧消费者（当前是调试 tap，后续编码/AI 直接注册到同一稳定帧出口）。旁路时不拷贝像素，原样转发采集帧租约；启用时从有界稳定帧池分配 NV12 1536×864 缓冲。两条路径都保持 `frame_id`、`sequence`、`capture_ts_mono_ns` 不变，且旁路/启用切换不改变消费者看到的帧租约语义。
- **IMU 直读**：`Mpu6050I2cSource` 直读 `/dev/i2c-3` 0x68（1 kHz ODR、DLPF_CFG=3、±500 dps、±2 g），`ImuReader` 后台轮询并保有最近样本环；样本时间为 I2C burst 完成后的 CLOCK_MONOTONIC。`ImuHealth` 以最近 500 ms 窗口计算采样率，要求 ≥200 Hz、样本陈旧 ≤200 ms 且 window span 足够；断流/低速率/设备不可用分别给出旁路原因，读取失败自动关闭并按 1 s 间隔重开。
- **时间对齐记录**：采集 SOF 与 IMU 样本都在 CLOCK_MONOTONIC 上；标定记录的 `time_offset_sec` 按 `camera_time = gyro_timestamp - time_offset_sec` 应用（即记录中的 `gyro(t_cam + offset)` 对齐到相机时刻 `t_cam`）。`FrameMeta.eis.imu_sample_ts_mono_ns` 记录帧参考时刻最近的原始陀螺样本时间，`imu_time_offset_sec` 记录所用偏移；诊断键 `imu.alignment` 给出同一口径。
- **稳定器**：`EisStabilizer` 读取标定的 `R_optical_imu`、陀螺零偏与 `time_offset_sec`，把陀螺转换到光学坐标系并积分 3-DOF 姿态；参考姿态用可配置时间常数（默认 0.5 s）低通跟随，实现相对稳定（不做绝对水平锁定）。卷帘快门按 `readout_time_ms` 与 `readout_direction` 计算每行/网格对应的采样时刻（默认 9 行网格，可配 1..16），再叠加镜头畸变模型、`K_stab` 与 80% 中心裁剪（1920×1080 → 1536×864）。默认 lookahead 为 0 帧；非 0 值会被节点拒绝并强制回 0，需重新核算 100 ms 感知预算才能启用。`K_stab`、虚拟旋转矩阵、源裁剪矩形、lookahead、行数、标定版本与 IMU 速率/样本时间全部写入 `FrameMeta.eis`；稳定帧的 `width/height/stride/uv_offset` 与 `calibration_version` 同步更新，调试 `/robot_webrtc/av/camera_info` 在 EIS 启用时发布 `K_stab`。
- **标定与旁路条件**：启动读取 `eis_calibration_file`（票 02 的版本化记录，当前板端记录未完成标定）。只有顶层 `calibration_version`、相机内参 K/D、`K_stab`、`R_optical_imu`、`time_offset_sec`、`readout_time_ms`、`readout_direction`、逐帧曝光可用性和陀螺零偏全部存在且有效才启用；缺失/畸形/版本或源尺寸不匹配、IMU 设备不可用/无样本/低速率/断流、GPU 初始化或 warp 失败、稳定输出池耗尽都会旁路并产出未变形采集帧，原因写进 `/diagnostics` 的 `eis.bypass_reason`/`eis.last_frame_reason`，状态级别降为 WARN（`capture running; EIS bypassed: ...`）。失败立即旁路；IMU、GPU 恢复需连续满足条件 `eis_recovery_stable_ms`（默认 2 s）才重新启用；标定文件每 `eis_calibration_reload_ms`（默认 5 s）重读，GPU 每 `eis_gpu_retry_ms`（默认 5 s）重试。旁路期间稳定器状态复位，IMU 断流恢复后从新帧重新起稳，不跨断流积分。
- **GPU 后端**：`GpuEisWarpBackend` 在 Mali-G610 上用 EGL/GLES3 + GBM 导入 NV12 的 R8/GR88 DMA-BUF，warp 到内部 RGBA，再输出 R8/GR88 的 NV12 DMA-BUF（渲染目标不可用时退回 glReadPixels + CPU NV12 转换）；每次 warp 结束做 DMA-BUF sync。构建时自动探测 EGL/GLES3/GBM/libdrm（`features.hpp` 的 `ROBOT_WEBRTC_HAVE_EIS_GPU`，能力汇总 `eis_gpu`）；缺失时 backend 初始化失败并按 GPU 失败旁路，不阻断包构建。
- **可观测性**：1 Hz `/diagnostics` 新增 `eis.*`（状态、旁路原因、标定完整性/缺失字段、GPU 后端/错误/重试、lookahead、输出尺寸与裁剪、帧计数/切换计数/丢弃计数、warp 延迟 last/p50/p95/max 与 33 ms 预算超限计数、输出池占用）与 `imu.*`（设备、可用/健康、速率、样本年龄、样本/错误计数、对齐口径）；`frame.*` 增加 `frame.eis_k_stab`、`frame.eis_virtual_rotation`、`frame.eis_matrix`、`frame.eis_source_crop`、`frame.eis_lookahead_frames`、`frame.eis_warp_rows`、`frame.eis_calibration_version`、`frame.eis_imu_*_*`。
- **参数**（默认值由 `EisStageConfig` 单点定义，迁移收口前用 `--ros-args -p` 覆盖，不写入兼容聚合 YAML）：`eis_enabled`、`eis_calibration_file`、`eis_imu_device`、`eis_imu_address`、`eis_imu_gyro_fsr`、`eis_imu_dlpf`、`eis_imu_rate_div`、`eis_min_imu_rate_hz`、`eis_imu_timeout_ms`、`eis_imu_max_gap_ms`、`eis_recovery_stable_ms`、`eis_lookahead_frames`、`eis_warp_rows`、`eis_stabilization_tau_s`、`eis_gpu_enabled`、`eis_gpu_device`、`eis_gpu_retry_ms`、`eis_calibration_reload_ms`、`eis_output_buffers`、`eis_warp_budget_ms`；非法 IMU 寄存器参数告警回退默认值，lookahead 强制 0。
- **验证**：新增主机单测 `test_eis_math`、`test_imu`、`test_eis_calibration`、`test_eis_stabilizer`、`test_eis_controller`、`test_eis_stage`；覆盖静态/旋转/卷帘/时间偏移/IMU gap、标定完整与缺失字段、控制器迟滞与失败原因、GPU 失败/恢复、IMU 断流/恢复、标定后补恢复、帧序列连续与旁路/启用切换，以及 18,000 帧（30 fps × 10 min）无池泄漏/无计划失败的主机浸泡。板端运行态 EIS/IMU 联调与板端 10 min 浸泡尚未在本环境执行（无板端连接）；硬件依据为票 02 基准（1080p30 GPU warp p95 2.33 ms ≤33 ms、IMU 直读 588 Hz），且当前 `eis_calibration_record.json` 标定不完整，板上按设计保持旁路。

## MPP 编码与发送队列（票 09）

- **模块**：`av/encode/` 提供与硬件无关的 `VideoEncoder` 接口（`video_encoder.hpp`）、Rockchip MPP 实现（`mpp_video_encoder.cpp`）、每观众有界发送队列（`encoded_frame_queue.hpp`）、异步编码阶段（`encode_stage.hpp`）与 ROS-free 诊断格式化（`encode_diagnostics.hpp`）。公共头不暴露 MPP 类型；主机无 MPP 时工厂返回空指针并带原因，`robot_webrtc_av` 仍可启动并按 `encode.available=false` 降级。
- **MPP 默认参数**（默认值单点在 `VideoEncoderConfig`）：H.264 Constrained Baseline（`h264:profile=66` + `h264:constraint_set=(1<<16)|3`）、level 40、无 B 帧、Annex-B、CBR 4 Mbps（bps_min 15/16、bps_max 17/16）、GOP 1 s（`encode_gop_frames=0` 时取 `fps`）、low-delay split `BY_BYTE` 8192、`EACH_IDR` 每个 IDR 带 SPS/PPS、`base:low_delay=1`、`max_reenc_times=0`、drop disabled；`mpp_init` 前输入/输出超时设 non-block。`encode_width/encode_height` 默认 0，跟随输入帧几何（EIS 旁路 1920×1080 或稳定输出 1536×864），几何变化/重配会重新 `MPP_ENC_SET_CFG` 并触发 IDR。
- **FrameLease 生命周期**：`EncodeStage::offer()` 在采集/EIS 消费者线程只做 `retain("encode")` 和非阻塞入队（默认最多 2 帧），由编码线程取出、提交 MPP；MPP 在最后一个分片（`is_eoi`）通过 `KEY_INPUT_FRAME` 归还输入帧后，才释放该 `FrameLease` 和输入的 DMA-BUF/内部缓冲区。编码输入优先 `MPP_BUFFER_TYPE_EXT_DMA` 导入租约的 DMA-BUF（零拷贝），布局不匹配或无 fd 时退化为按行拷贝到内部 MPP buffer。
- **关键帧接口**：`EncodeStage::requestKeyframe()`（PLI/新观众）、`addOutput()`（新观众自动请求 IDR）、丢弃输入或发送队列溢出时自动请求；请求合并在下一次 `putFrame` 前执行 `MPP_ENC_SET_IDR_FRAME`，不阻塞采集。新注册的输出会跳过键帧前到达的非关键帧，保证该观众第一个入队 AU 是 IDR；`removeOutput()` 只摘除队列，不触碰共享编码器。
- **有界发送队列**：`EncodedFrameQueue` 按字节预算（默认 4 MiB/观众）非阻塞 `push`；溢出时先丢最旧非关键帧并返回 `keyframe_needed` 由 `EncodeStage` 请求 IDR；队列只剩关键帧时，新关键帧替换最旧关键帧，新非关键帧被丢弃并请求 IDR。队列深度（当前/峰值帧数与字节数）、`dropped_non_keyframes`/`dropped_keyframes`/`dropped_incoming`/`keyframe_requests` 全部进入统计与诊断。
- **AV 节点接线**：`robot_webrtc_av` 把 `EncodeStage::offer` 注册为 `EisStage` 的稳定帧消费者（与调试 tap 并列，旁路/启用两条路径一致）；当前尚未接 WebRTC 传输，节点注册一个 `monitor` 输出队列并在发布线程排空，用于运行时验证编码链路；票 11 接入观众时按观众注册/摘除输出队列即可。编码统计进入 5 s 采集日志与 1 Hz `/diagnostics` 的 `encode.*`（含 `encode.latency_ms_p50/p95/max`、`encode.input_queue_depth`、`encode.encoder_buffers_imported/copied`、`encode.output.<name>.*`）。
- **参数**（默认值由 `EncodeStageConfig`/`VideoEncoderConfig` 单点定义，暂用 `--ros-args -p` 覆盖，不写入兼容聚合 YAML）：`encode_enabled`、`encode_bitrate_bps`、`encode_fps`、`encode_gop_frames`、`encode_level`、`encode_width`、`encode_height`、`encode_low_delay_split`、`encode_split_arg`、`encode_max_pending_frames`、`encode_max_queue_bytes`；非法值告警回退默认。
- **验证**：主机单测 `test_encoded_frame_queue`（5 项：溢出丢最旧非关键帧、关键帧保留/替换、超大帧拒绝、清空）与 `test_encode_stage`（9 项：AU 元数据与租约释放、新输出首帧 IDR 且跳过更早非关键帧、GOP 请求/PLI 关键帧、发送队列溢出触发 IDR、慢编码不阻塞 offer 且丢最旧待编码帧、重配 IDR、超大关键帧被拒后新输出继续等待 IDR、诊断字段、18,000 帧/10 min 模拟无租约/队列泄漏）。板端 gtest 仅在 `ROBOT_WEBRTC_HAVE_MPP` 时构建：`test_mpp_encoder` 用真实 MPP 验证 1080p30 Constrained Baseline（SPS profile 66/level 40、无 B 帧）、GOP/强制 IDR、DMA-BUF 导入零拷贝、几何/码率重配以及 `EncodeStage` 完整链路；`ROBOT_WEBRTC_MPP_SOAK_SECONDS` 可运行 10 min 板端浸泡。板端实测（LubanCat-5，`/dev/mpp_service`，1080p30 DMA-BUF 输入，`EncodeStage` + MPP，600 s）：offered/encoded/popped 18001/18001/18001、keyframes 601、平均 4.33 Mbps、put_failures 0、输入丢弃 0、租约全部归还、RSS 8516→18024 kB（+9.5 MB，MPP 内部缓存）、句柄与线程数稳定（阈值内）；板端 `colcon build` 与 `ctest` 32 项全部通过。机器可读摘要见 `tools/webrtc/results/ticket09_encode_board.json`。

## AV WebRTC 视频推流与观众管理（票 11）

- **链路位置**：`av/webrtc/` 新增 ROS-free 模块：`AvWebRtcSession`（libdatachannel PeerConnection、H.264 SendOnly video track、RTP packetizer/SR/NACK/PLI、`av-control` DataChannel、观众/会话生命周期；libdatachannel 回调只入队，事件由 `pump()` 在 owner 线程处理）、`AvWebRtcBridge`（对接 `EncodeStage`：注册 `meta` 输出、按观众队列 pump、生成 frame_meta、处理 `media_config`/关键帧请求与延迟 ack）、`AvWebRtcRuntime`（组合信令 endpoint=`av`、信号回调原始帧入队、在 `poll(now_ns)` 串行处理 offer/answer/candidate/bye、拒绝继电器与 bridge poll）、`av_webrtc_diagnostics.*`（ROS-free `webrtc.*` 诊断键）与 `frame_meta.*`（RTP 时间戳派生与 1.5 s 环形缓冲）、`av_control_protocol.*`（JSON 解析/序列化）；公共头不暴露 libdatachannel 类型（票 12 的私有实现头 `av_media_handlers.hpp` 仅由 `.cpp` 使用，不安装、不进入公共 API）。AV 节点新增 `robot_webrtc_av_webrtc` 目标，只做参数/发布器/定时器/`/tf` 订阅接线与 `webrtc_->poll()`；`av` 与 `control` 层互不 include。
- **视频协商**：与票 04 基准一致：从 offer 的 H.264 codec 选 `packetization-mode=1` / `profile-level-id=42e01f` 的 payload type（优先；否则任一 H.264），`Description::Video(mid, SendOnly)` + `addH264Codec`，按 offer 的 `a=mid` 对齐；每观众独立 `PeerConnection`/track，共享一台编码器。RTP 时间戳 = 采集 SOF 单调时钟按 90 kHz 缩放后截断 32 位（`rtp_timestamp_from_capture_mono_ns`），与 `frame_meta.rtp_timestamp` 同源（`packetizer` 用 `FrameInfo(rtp_ts)` 发包）；`H264RtpPacketizer(Annex-B)` 链上挂 `RtcpSrReporter`、`RtcpNackResponder(512)` 与 `PliHandler`。
- **观众上限与 IDR**：默认最多 4 个观众（`webrtc_max_viewers` 校验 1..4）；第 5 个新 offer 在创建 PC 前返回 `kBusy`，节点经信令回 `bye` `{session_id, reason:"busy", max_viewers:4}`。新观众在 `EncodeStage::addOutput` 与 track open 时请求 IDR；浏览器 `keyframe_request` 与 RTCP PLI（`track->requestKeyframe()`）也调用 `EncodeStage::requestKeyframe()`。单观众断开/信令 bye 只移除自己的输出队列并关闭自身 PC/track/DataChannel，编码器与其他观众继续（`EncodeStage::removeOutput` 不触碰共享编码器）。
- **`av-control`（可靠有序 JSON）**：
  - 下行：`media_state`（encoder/width/height/fps/bitrate_bps/gop_frames/viewers/max_viewers/encoding，DataChannel open 及状态变化时广播）、`frame_meta`（每编码帧一条：`rtp_timestamp`、`frame_id`/`sequence`、`capture_ts_mono_ns`、`ros_stamp_ns`、`encode_done_ts_mono_ns`、宽高、`keyframe`、`camera_model`/`ros_frame_id`/`calibration_version`、`k_stab_version`、`eis{valid,k_stab[9],virtual_rotation[9],source_crop[4],lookahead_frames,warp_rows}`、`pose{valid,map_from_base,base_from_camera}`，pose 有效时含 target/source frame、`stamp_ns`、`translation[3]`、`rotation[4]`）、`keyframe_ack`、`media_config_ack`、`control_error`。
  - 上行：`keyframe_request`（任意观众）、`media_config`（`width`/`height`/`fps`/`bitrate`，兼容 `bitrate_bps`；仅 `operator`/`admin`，`viewer` 回 `ok:false,error:"forbidden"`；宽高必须同时给出且为偶数，fps 1–60，码率 100 kbps–100 Mbps；调用 `EncodeStage::requestReconfigure` 触发 IDR，`media_config_ack` 等编码器真正应用配置后才发送，应用失败回 `ok:false` 并计数；票 12 起宽高变更经 `VideoScaler` 缩放生效，仅在 scaler 不可用时回 `ok:false,error:"resolution_change_unsupported"`，fps/码率可热更新）、`e2e_report`（计数保留，供票 12 弱网策略使用）。畸形/未知消息回 `control_error`。
  - `frame_meta` 环形缓冲：AV 侧 `FrameMetaRingBuffer` 默认 1.5 s（`frame_meta_buffer_ms` 校验 1000–2000，C++ 查询方法 `find_by_rtp_timestamp`/`find_by_capture_ts`）；Web 侧新增零构建依赖 ES module `web/frame-meta-buffer.js`（`FrameMetaRingBuffer.push/findByRtpTimestamp/findByCaptureTs/latest`，按 RTP 32 位回绕做最近邻匹配），用 Node 24（Electron run-as-node）`node --test web/frame-meta-buffer.test.mjs` 4 项通过；控制台票 16/17 接入 `rVFC.rtpTimestamp` 直接查表。
- **重连与 ICE restart**：同 `session_id` 的新 offer 重建服务端 PC、清空并等待首个 keyframe（`reconnects++`），保留观众名额与输出队列。libdatachannel 0.24.1/libjuice 不能对既有 PC 做 ICE restart：带 `ice_restart:true` 的 offer 返回 `kIceRestartUnsupported`，`AvWebRtcRuntime` 经信令回 `ice_restart_result {ok:false, reason:"ice_restart_not_supported", fallback:"full_rebuild"}`（`hub.py` 只允许设备发该类型并转发字段）；浏览器收到后重建自己的 PC、用同一会话发普通 offer，AV 随即完整重建并触发新 IDR（loopback 测试覆盖重建后首帧为 keyframe）。因此接口不能称“ICE restart 通过”，验收按“完整重建 + IDR”落地。PC 自身失败/关闭、track/control 关闭由事件队列清理并进入 `webrtc.viewers_closed`/`last_closed_session`/`last_closed_reason` 诊断，不会触碰共享编码器。
- **诊断与参数**：1 Hz `/diagnostics` 由 `av_webrtc_diagnostics_fields` 输出 `webrtc.*`（enabled/signaling_configured/signaling_state/signaling_error/max_viewers/viewers/offers_*/rejected_busy/ice_restart_*/reconnects/pli_requests/keyframe_requests/frames_sent/keyframes_sent/bytes_sent/drops/send_failures/control_messages_*/frame_meta_*/e2e_reports_received/media_configs_{accepted,rejected,failed}/viewers_closed/last_closed_*/meta_output_registered/encode_running/encode_error）与每观众 `webrtc.viewer.<session_id>.*`（role/track_open/control_open/frames_sent/keyframes_sent/bytes_sent/pli_count/reconnects）。参数默认值单点在 `AvWebRtcRuntimeConfig`（`streaming` 默认 true、`signaling_url`、`signaling_device_id`、`signaling_secret`、`ice_servers`（ready 未给 ICE 时的回退 URI 列表）、`pose_enabled` 默认 true、`webrtc_max_viewers` 1..4、`webrtc_max_queue_bytes`、`webrtc_max_track_buffer_bytes`、`frame_meta_buffer_ms` 1000..2000、`robot_id`），节点 `declare_parameter` 从该默认值出发，再用 `validate_av_webrtc_runtime_config` 校验并告警回退（有单测）。`pose_enabled` 时节点订阅 `/tf`、`/tf_static`，按捕获时间查 `map←base_link` 与 `base_link←camera`，查不到时 `pose.valid=false`，相机帧取 `FrameMeta.ros_frame_id`。`streaming=false` 或未配置 `signaling_url` 时 AV 不连信令，本地采集/编码/诊断仍工作；兼容聚合 YAML 未新增参数（按开发手册迁移期约束，暂用 `--ros-args -p` 覆盖）。
- **信令**：`SignalingClient` 补充 `ping`→`pong` 心跳应答（hub 10 s ping / 30 s timeout，否则设备 30 s 被踢）、解析 offer `ice_restart` 与 `ok/reason/fallback/max_viewers`；VPS `RELAY_TYPES` 增加 `ice_restart_result`，`bye` 可带 `reason`/`max_viewers`（协议见 `deploy/vps/README.md`）。
- **验证**：主机 `colcon build --base-paths app/src --packages-select robot_webrtc --cmake-args -DBUILD_TESTING=ON` 通过；`colcon test --packages-select robot_webrtc` 665 项 0 errors / 0 failures（116 skipped 为既有 cppcheck 等跳过），含新增 gtest `test_frame_meta_buffer`(4)、`test_av_control_protocol`(6)、`test_av_webrtc_runtime`(3：参数校验回退、禁用/缺配置状态、诊断字段)、`test_signaling_client` 新增 2 项、真实 loopback `test_av_webrtc_loopback`(4，位于 `test/unit/av/`：libdatachannel 对端验证 SOF 派生 RTP 时间戳、首帧 keyframe、frame_meta 与 RTP 对齐、keyframe_request/PLI→IDR、viewer/operator 角色门控 media_config（fps/码率重配、几何变更拒绝）、第 5 观众 busy、单观众断开后编码器继续、ICE restart 拒绝后完整重建+IDR)；Web buffer 4 项测试通过；AV 节点 `capture_enabled:=false streaming:=false` 冒烟确认输出 `webrtc.*` 诊断键。VPS signaling pytest 未在本机执行（宿主 Python 缺 fastapi），仅 `py_compile` 通过；真实浏览器/Edge/板端 Chromium 播放沿用票 04 证据（Chromium 151 headless 四路 1536×864 `playable=true`、packetsLost 0；Edge 未在板端实测）；本机无相机/MPP，未复跑板端真实相机→EIS→MPP→WebRTC 整链（板端相机设备缺失边界见票 09），待相机设备启用后复跑。

## 音频管线：ALSA/Opus/AEC/PTT（票 10）

- **模块**：`av/audio/` 全 ROS-free。`audio_config`（`AudioConfig` 默认值单点 + `validate_audio_config`，按票 03 板端基准取 `hw:0,0`/`plughw:0,0`/20 ms period/80 ms buffer/Opus 20 ms 32 kbps/APM delay 81 ms）；`audio_policy`（`volume_percent_to_raw` 线性幅度→dB 映射 40%→PCM raw 176、`AudioDegradeState` 半双工、`AudioPttPolicy` 仅门控浏览器→机器人方向）；`audio_types`（`EncodedAudioPacket`、`AudioStatus`、`AudioMediaState`、`AudioControlRequest`、`AudioControlPort` 接口）；`audio_diagnostics`（ROS-free `audio.*` 诊断键与 `/robot_webrtc/audio_state` JSON）；`audio_codec`/`echo_canceller`/`audio_io` 三个后端接口，ALSA/Opus/WebRTC APM 头只出现在 `.cpp`。
- **AudioPipeline**：自持音频线程。每 period 按 播放（取远端包→Opus 解码→按 `AudioPttPolicy` 门控，far 参考即写出的 PCM）→ 半双工门控（AEC 不可用且播放活跃时 `mic_muted`，hangover 排空后放开）→ mixer（音量/`Capture Mute`/`Left/Right Channel` 只在变化时写）→ ALSA 写→ ALSA 读（立体声下混单声道）→ APM（AEC/NS/AGC，每 10 ms 帧 `AnalyzeReverseStream`+`set_stream_delay_ms`+`ProcessStream`）→ Opus 编码入有界队列（票 12 排到音频轨）。`take_encoded_packet` 是机器人→浏览器出口。
- **启动与回退**：先开 `hw:0,0`，失败退 `plughw:0,0`；两者都失败仍启动 worker 并在 `reopen_backoff_ms` 后重试，设备晚到也能恢复。启动序列先向播放预填充 4 period 静音再 `snd_pcm_start` 采集。xrun 用 `snd_pcm_recover(err, 1)`，播放侧 recover 后重预填充并 `snd_pcm_start`；连续 `max_consecutive_failures` 次失败关闭并重开 PCM。AEC 初始化失败或连续 `aec_failure_threshold` 次 `ProcessStream` 失败即 `degrade` 到半双工并上报 `degraded`。
- **PTT/静音/音量**：机器人→浏览器默认开，浏览器→机器人默认 PTT。`set_ptt_active` 松开或 `set_speaker_muted(true)` 清空远端队列防积压；PTT 独立于半双工门控。控制从三个入口进来：AV 节点参数（`audio_volume_percent`/`audio_ptt_mode` 启动默认）、浏览器 `av-control` 的 `audio_control`（仅 operator/admin，viewer 回 `forbidden`）、以及节点未直连的运行时 setter。
- **可观测性**：1 Hz `/diagnostics` 新增 `audio.*`（enabled/available/open/running/degraded/aec_available/device/fallback_active/mixer/ptt_active/mic_muted/speaker_muted/volume/volume_raw/capture_gain_raw/xruns/recoveries/reopens/encoded_*/decoded_* 等）；诊断级别在 audio unavailable 或 degraded 时至少 WARN。AV 以 1 Hz 发布 `/robot_webrtc/audio_state`（`std_msgs/String` JSON），字段名与 Data 节点遥测 `update_audio_json` 契约一致：`ptt_active`/`speaker_muted`/`mic_muted`/`volume`/`degraded`（另有 enabled/available/aec_available/device/fallback/计数）。媒体统计侧：`av-control` 的 `media_state` 内嵌 `audio` 对象（同一批字段），`audio_control_ack` 回显生效后的 `audio`。
- **WebRTC 接线**：`AvWebRtcBridge::set_audio_port` + `handle_control` 新增 `kAudioControl` 分支（角色门控、失败回 `audio_control_ack` 带原因）；观众断开/`close_session`/`close_all` 调 `release_ptt()` 防止 PTT 悬挂；`AvWebRtcSession::set_media_state` 把 audio 字段并入变化检测。libdatachannel/第三方类型仍只在 `.cpp`。
- **依赖探测**：CMake 新增 `ROBOT_WEBRTC_WEBRTC_APM`（`webrtc_audio_processing` 头 + 库）与 `ROBOT_WEBRTC_AUDIO_DEPS_DIR`（项目本地 `deps/audio/<arch>/usr`，也自动找 `/home/cat/work/audio-bench/deps/usr` 与 `$HOME/local`），`features.hpp` 加 `ROBOT_WEBRTC_HAVE_WEBRTC_APM`，能力汇总加 `webrtc_apm`；缺失时工厂返回空指针并带原因、`robot_webrtc_av` 仍可启动并按 `audio.available=false` 降级，不阻断 x86 构建。ALSA/Opus/APM include 标为 SYSTEM 以免第三方头警告污染。
- **参数**（默认值单点 `AudioConfig`，兼容聚合 YAML 未新增，暂用 `--ros-args -p` 覆盖）：`audio_enabled`、`audio_device`、`audio_fallback_device`、`audio_mixer_device`、`audio_period_frames`、`audio_periods`、`audio_prefill_periods`、`audio_volume_percent`、`audio_capture_gain_raw`、`audio_aec_enabled`、`audio_aec_delay_ms`、`audio_opus_bitrate_bps`、`audio_opus_complexity`、`audio_opus_fec`、`audio_opus_dtx`、`audio_ptt_mode`、`audio_state_topic`；半双工 hangover、AEC 失败阈值与远端/编码队列深度仅保留在 `AudioConfig` 默认值中。非法值告警回退（有单测）。
- **验证**：主机 `colcon build`/`colcon test` 全量 778 项 0 失败；新增 `test_audio_policy`(10：音量映射/半双工/PTT 门控/默认值/校验回退/诊断/状态 JSON/媒体视图)、`test_audio_pipeline`(12：假后端确定性单 period，默认开机器人→浏览器编码、`hw:0,0`→`plughw:0,0` 回退与设备晚到恢复、PTT 门控与松开清空、mic 静音停编码并驱动 `Capture Mute`、AEC 不可用/运行失败退半双工并计数、xrun recover、连续失败重开 PCM、音量/`audio_control` 校验与禁用态、远端队列有界保最新、编码队列丢最旧带序号、worker 线程跑通）、`test_audio_backends`(3：真实 ALSA 打开失败带原因、Opus 包长 40–160 B 与回环、WebRTC APM 连续 20 帧不 BAD_DATA)；`test_av_control_protocol` 新增 2（`audio_control` 解析与别名、`media_state`/`audio_control_ack` 带 audio）、`test_av_webrtc_loopback` 新增 `AudioControlIsRoleGatedAndCarriedInMediaState`（真实 libdatachannel 对端：viewer 拒绝、operator 生效、媒体状态携带、持有者断开会释放 PTT 而次要观众断开不会）；新增 AV 节点契约测试 `test_av_node_audio`（拉起真实 `robot_webrtc_av` 可执行文件，`capture/encode/streaming/audio` 关闭，验证 `/robot_webrtc/audio_state` 发布、`/diagnostics` 的 `audio.*` 键、参数覆写与校验回退：`audio_device=hw:9,9`、`audio_aec_delay_ms=-5→81`、`audio_volume_percent=40→raw 176`）；板端 gtest `test_audio_board`（`ROBOT_WEBRTC_AUDIO_SOAK_SECONDS`）用真实 `hw:0,0`+Opus+APM 跑全双工与 5 s PTT 窗口，验证流稳定与 RSS。板端（LubanCat-5，`hw:0,0`）`colcon build` + 音频 ctest 5/5 通过（`ROBOT_WEBRTC_HAVE_ALSA/OPUS/WEBRTC_APM=1`）；参数化回退实测：`-p audio_device:=hw:9,9 -p audio_fallback_device:=hw:0,0` 启动日志 `device=hw:0,0 fallback=active aec=active`。真实后端 600 s 浸泡（5 s PTT 按压/5 s 松开窗口，修复后）：30002 periods、encoded 30002 / decoded 14992、encode/decode/aec 错误均 0、`aec_blocks=30002`、**xrun 0**、超时/IO 错误 0、RSS 9292→9356 kB；`/robot_webrtc/audio_state` 在板端 AV 节点实测发布。此前 600 s 浸泡曾出现 91 次成对 xrun（全部恢复、0 重开）；根因是 worker 每周期 `sleep_for(period - elapsed)` 的 ~0.15 ms 定时器过冲把循环拖慢到 ~20.15 ms，约 13 s 耗尽 80 ms 播放缓冲，已改为由 ALSA 等待负责节拍并复测 0 xrun（证据 `tools/webrtc/results/ticket10_audio_board.json`）。**扬声器接口损坏，未做任何板端发声验证**：浸泡只验证 ALSA 播放流与管线稳定，不代表可听输出；声学 ERLE/环回延迟沿用票 03 证据（43.15 dB / 81.2 ms）；真实浏览器音频轨与 e2e 延迟（局域网 p95 ≤200 ms/广域网 ≤300 ms）归票 12 的音频轨道与 Web 控制台接入。板端同步/构建/浸泡脚本为 `tools/sync_build_robot_webrtc.sh`。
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

## 遥测与地图快照（票 14）

Data 节点在同一个 Data PeerConnection 上向已认证会话推送两条遥测 DataChannel（浏览器创建；服务端只发不收）：

- `telemetry-state`：不可靠无序（`ordered=false, maxRetransmits=0`）JSON，默认 10 Hz，`seq` 每条递增；单条硬上限 16 KB（`telemetry_max_bytes`，超限时按固定顺序缩减 `nav.path`/`waypoints`/`footprint`/`joints`/字符串并标记 `truncated:true`、`degraded_reason` 追加 `state_truncated`）。
- `telemetry-map`：可靠有序二进制地图快照。每条消息是长度前缀信封 `u32 total_len | u32 magic("RMAP") | u32 json_len | metadata JSON | payload slice`，所有整数小端；默认 32 KB 分块（`telemetry_map_chunk_bytes`，上限 32768）。元数据 JSON 含 `schema_version`、`msg_id`、`version`、`kind`（`global`/`local`）、`frame_id`、`width`、`height`、`resolution`、`origin_x`、`origin_y`、`encoding`、`total_size`、`chunk_index`、`chunk_count`；局部快照另含 `map_to_odom:{x,y,yaw,valid}`（TF 未就绪时 `valid=false`，Web 不应把局部图放到 map 原点）。全局占用图编码为 8-bit 灰度 PNG（occupied=0、free=254、unknown=205）；局部代价地图为原始 uint8（unknown=255、cost 0..100），单条消息 2–5 Hz（默认 4 Hz，参数 `telemetry_local_map_max_hz` 越界时告警并使用默认 4）。接收端按 `msg_id` 重组分块、按 `version` 整图替换，丢弃旧版本/旧 `msg_id`/重复包；新版本开始时清掉未完成分块。Data 节点只保留每种地图的当前快照分块，新地图替换旧缓存，重连时重发当前完整快照。
- 重连：会话认证后、DataChannel 打开时，下一个遥测 tick 先发完整 `telemetry-state`（首次必带 `health`）和当前全局/局部地图全部分块；会话关闭或重新 offer 时清掉该会话的已发版本记录。
- `telemetry-state` 字段：`schema_version`、`seq`、`ts_mono_ms`、`ts_epoch_ms`、`session_role`、`degraded_reason`、`pose{frame_id,x,y,yaw_rad,vx_mps,wz_radps}`、`nav{state,goal_id,source,goal_distance_m,goal{x,y,yaw},waypoints,current_index,path,footprint,global_map_version,local_map_version}`、`vehicle{speed_mps,battery_percent,voltage_v,charging,wheel_speeds_mps,steer_rad,joints,diagnostics{level,summary},estop_latched,motion_armed,authority_mode,active_controller_id,lease_remaining_ms,last_reject_reason,last_transition_reason,speed_limit_mps,steer_limit_rad,local_override_active,control_latency_p95_ms,arbiter_latency_p95_ms}`、`audio{ptt_active,speaker_muted,mic_muted,volume,degraded}`，以及 1 Hz 内嵌的 `health{cpu{avg_percent,per_core},npu{util_percent,freq_mhz},memory{used_mb,total_mb},temperature_c,network{rx_bps,tx_bps,rtt_ms},services{av,data,rkaiq,can0,audio,encoder,npu},uptime_s}`。
- 数据来源：位姿/里程计 `/odom`（`map`→`odom` TF 可用时合成 map 位姿；TF 未就绪时诚实标为 `odom` 帧并把 `map_to_odom.valid` 置 false）、`/battery_state`（percentage 按 0..1 换算 0..100；网关只发布 NaN 时电压回退取 `/diagnostics` 的 `CAN 0x205 Status+Battery` 中 `battery_valid=true` 的 `battery_mV`）、`/joint_states`、`/diagnostics`（E-stop 安全链沿用票 13；服务健康取 `robot_webrtc_av` 与 CAN/STM32 等诊断状态，音频状态读 `audio.*` 诊断键）、`/map`（global）、`/local_costmap/costmap`（local）、`/plan`、`/local_costmap/published_footprint`、`/goal_pose`（RViz 目标点，`source=rviz`）、可选 `/robot_webrtc/audio_state` JSON；轮速 `wheel_speeds_mps[L,R]` 由 `vx ± wz × wheel_track_width_m / 2` 计算（默认 0.195 m，与 can_gateway `chassis.track_width_mm` 校准默认一致）；板端健康直接采样 `/proc/stat`、`/proc/meminfo`、`/proc/net/dev`、`/proc/uptime`、`/sys/class/thermal`、RK3588 NPU devfreq/debugfs（不存在时保持 0）。`health.network.rtt_ms` 当前无数据源保持 0；`health.services.audio/npu` 无对应诊断时保持 `unknown`；`scan`（可选抽稀激光）按规格默认关闭，未包含本票实现。Data 不订阅、不转发 AV 感知、视频/音频媒体时延或 `media_stats`；`telemetry-state` 只含控制时延 `control_latency_p95_ms`/`arbiter_latency_p95_ms`。
- 票 15 接入 Web/RViz 目标点后通过 `TelemetryPublisher::set_nav_goal`/`set_nav_current_index`/`set_nav_state` 把已受理路线写入 `telemetry-state.nav`；在此之前 `/goal_pose` 给出单点 RViz 目标（`source=rviz`、`waypoints=[goal]`）。
- 参数默认值唯一定义在 `TelemetryPublisherConfig`（`telemetry_state_period_s=0.1`、`telemetry_health_period_s=1.0`、`telemetry_max_bytes=16384`、`telemetry_map_chunk_bytes=32768`、`telemetry_local_map_max_hz=4.0`、`telemetry_board_health_enabled=true`、`telemetry_wheel_track_width_m=0.195` 及上述 topic 名），兼容聚合 YAML 不重复默认值，可用 `--ros-args -p <name>:=<value>` 覆盖；周期非正、字节上下界越界、局部图频率越界或轮距非法时都会告警并回退默认值。
- 验证：主机（VM，ROS 2 Humble）`colcon build --base-paths app/src --packages-select robot_webrtc --cmake-args -DBUILD_TESTING=ON` 通过；`colcon test --packages-select robot_webrtc` 736 项 0 errors / 0 failures（128 项按环境跳过，含 cppcheck）。新增 `test_telemetry_state`（契约字段/无 AV 字段、seq 单调、health 1 Hz、超限截断、非有限数归零）、`test_map_snapshot`（PNG 灰度映射、32 KB 分块乱序重组、版本/旧包丢弃、重复/冲突/畸形帧、局部 map_to_odom、缓存替换与清理）、`test_board_health`（/proc、/sys 解析与差值采样）、`test_telemetry_publisher`（ROS 输入→状态、地图节流、票 15 hooks）、`test_data_node_topics`（遥测参数默认值、输入 topic 订阅存在、无 AV 感知/媒体订阅）；`test_data_channel_loopback` 用真实 libdatachannel 验证 `telemetry-state`/`telemetry-map` 两条通道。板端实际运行与真实浏览器渲染验收留待票 16/17 的端到端场景。

## 感知调度与双模型 RKNN（票 19）

`av/perception/` 实现 ROS-free 的 `PerceptionStage`：EIS 稳定帧消费者 `offer()` 非阻塞保留一个最新帧到 inbox；
dispatcher 按 `frame_id` + 自适应 stride（默认 30 fps 输入、10 fps 目标 → stride=3）选中候选帧，把 NV12 像素复制到 AI 自己拥有的
有界共享帧环（默认 4 槽），再同时投给 seg/depth 两个独立 WorkerPool；每个模型 worker 独占一个 RKNN context、各自独立 IO mem
（`dup_context` 默认 **false**：WP0 实测 RKNN 2.3.2 的 `rknn_dup_context` 与零拷贝 native 输出组合下 dup context 不写 native 输出，启用前需逐模型验证契约），`prepareInput()` 做 RGA letterbox（seg 640，灰边 114）或 stretch（depth 768）直写 RKNN 输入 mem，
`run()` 阻塞推理并把 `RKNN_QUERY_NATIVE_NHWC_OUTPUT_ATTR` 紧凑输出（FP16/INT8）复制为 `RawTensor`；join 线程按 `frame_id` 顺序等
同帧两模型完成（超时/单模型失败也可发布 partial），超过 TTL 的结果丢弃计数，通过 `set_result_sink` 交给票 20 的后处理与
`av-perception` 发布。降级梯级为 10 Hz → 5 Hz → 关深度 → 停 AI（持续压力窗口 + 稳定恢复窗口的迟滞），RGA 并发有界（默认 2）。

- **帧环拷贝而不是长期持有 EIS/capture 的 FrameLease**：AI 背压/慢推理不会耗尽采集或 EIS 输出池；inbox 只保留 1 个 lease。
  为此 AV 节点默认采集 `num_buffers` 4→8、EIS `output_buffers` 3→6（给 encode + EIS dispatch + 感知 inbox 留余量，EIS 池上限 16）。
- **核心文件**：`include/robot_webrtc/av/perception/{perception_stage,model_executor,model_output,frame_ring,degradation_ladder,perception_diagnostics}.hpp`
  与 `src/av/perception/*`；`rknn_model.cpp` 仅在 `ROBOT_WEBRTC_HAVE_RKNN && ROBOT_WEBRTC_HAVE_RGA` 时编译真实后端，主机返回明确的
  unavailable 错误。RGA 头只出现在 `rknn_model.cpp`，公共头不暴露 RKNN/RGA 类型。
- **AV 节点参数**（默认值全部来自 `PerceptionStageConfig`）：`perception_enabled`（默认 true）、`perception_seg_model`、
  `perception_depth_model`、`perception_seg_input_{width,height,mode}`、`perception_depth_input_{width,height,mode}`、`perception_seg_cores`、
  `perception_depth_cores`、`perception_seg_workers`、`perception_depth_workers`、`perception_depth_enabled`、`perception_dup_context`、
  `perception_ring_capacity`、`perception_in_flight_window`、`perception_join_timeout_ms`、`perception_result_ttl_ms`、
  `perception_input_fps`、`perception_target_fps`、`perception_min_fps`、`perception_max_fps`、`perception_adaptive`、
  `perception_max_rga_concurrency`、`perception_worker_cpus`、`perception_control_cpus`。核心掩码写法：`auto,auto`、`0,1`、`7,7`、`0+1,2`。
  输入尺寸必须为 32 的倍数；非法配置记录告警并关闭感知，不阻塞媒体。
  **CPU 亲和默认值（RK3588）**：`perception_worker_cpus` 默认 `4,5,6,7`（A76）、`perception_control_cpus` 默认 `0,1,2,3`（A55）。
  原因：RKNN 在 `rknn_run()` 内执行 CPU 算子（n-depth 640×480 有 3 个 CPU Resize，seg 也有 CPU 阶段）和 native 输出拷贝，
  都跑在 worker 线程上；worker 落 A55 时整进程 taskset 对照 2+2 stage p95 108.1 ms、seg run p50 100 ms、depth run p50 69.8 ms，
  落 A76 时为 p95 65.2 ms、60.6 ms、40.1 ms（`tools/npu/yolo26/results/ablation/perception_stage_smoke.md` §6）。
- **诊断**：`perception.*` 键（`perception_diagnostics_fields`）包含队列/环水位、drop/TTL/超时/迟到/单模型失败计数、
  `perception.model_max_ms_{p50,p95,p99,max}`、`perception.join_ms_*`、`perception.system_ms_*`（采集 SOF→join 完成）、
  seg/depth 的 RGA prepare 与 run 分位、stride/fps 与 `perception.degrade.*`。
- **测试**：`test_frame_ring`（拷贝/满丢最新/不持有池 lease）、`test_degradation_ladder`（10→5→关深度→停 AI 与恢复迟滞）、
  `test_perception_stage`（同帧 strided join、window 满丢最新、depth 失败 seg-only、seg 失败仍 join、join 超时+迟到丢弃、TTL、
  RGA 并发上限、降级梯级完整路径、stop/restart、诊断字段、核心掩码/letterbox 变换）。
- **板端真实冒烟**（`tools/npu/yolo26/perception_board_smoke.cpp`，结果 `tools/npu/yolo26/results/ablation/perception_stage_smoke.md`）：
  - n-seg FP16 640 + n-depth INT8 640×480 rect（NYU32 校准，SHA 5b12e541…），10 Hz、30 fps 源、2+2 AUTO window4：
    60/60 帧 `seg_ok`+`depth_ok`、0 丢帧/超时/过期；cache-sync 修复后 stage 内 `system_ms`（offer→join，不含采集 DQ/EIS）
    p50/p95 62.7/64.3 ms、1+1 分核 62.9/64.1 ms（f3b，未绑核但恰好落在 A76）；
    绑核（`--worker-cpus 4,5,6,7 --control-cpus 0,1,2,3`）后 8 s 2+2 62.0/63.0 ms、1+1 63.6/64.3 ms。
  - **绑核 10 分钟长跑**（600 s、10 Hz、30 fps 合成源，板上无其它 NPU 进程）：2+2 AUTO 6000/6000 帧、1+1 6000/6000 帧，0 丢帧/超时/过期、degrade 0；
    2+2 `system_ms` p50/p95/p99/max 63.1/64.7/69.5/71.8 ms，1+1 63.4/64.3/64.7/67.2 ms（stage 级，无采集/EIS/3D/发布/视频并发；
    板上另有空闲 AV 节点占用 4 个 context 时 2+2 p95 68.6 ms）。
  - n-seg FP16 + n-depth FP16 768 基线同口径 p95 ≈174 ms；n-seg FP16 + n-depth INT8 768 p95 ≈107 ms。
  - **cache-sync 缺陷（已修，commit `1be2529`）**：`prepareInput()` 在 RGA `improcess` 写 input mem 后缺 `rknn_mem_sync`，RKNN 2.3.2 从第 2 帧起
    间歇读到旧 input cache（seg 多帧 core0 8/15、core7 6/10 clean；输出也有 0.66–0.79 的 FP16 word 不一致）。修复：RGA 后
    `rknn_mem_sync(BIDIRECTIONAL)`、读 output 前 `rknn_mem_sync(FROM_DEVICE)`；修复后 core0/core7 各 15/15 逐 bit 干净，depth 654 gate 与
    smoke 复测通过（`tools/npu/yolo26/results/ablation/prod_path_gate.md` §3.5）。
  - **RGA letterbox 灰边不再用 `imfill`**：当前板端 librga 2.2.0 对 dma-buf fd 的 RGB888 `imfill` 返回 EINVAL（`RGA_COLORFILL fail`，
    `rga_letterbox_test` 也复现 border 未填）；`rknn_model.cpp` 在源几何变化时用 CPU 把 RKNN 输入 mem 整块填 114 并 `rknn_mem_sync(TO_DEVICE)`，
    之后每帧只让 RGA `improcess` 写内矩形。
  - **seg 后处理**（CPU，票 20 接入）：`SegDecoder` 优化后 Model mask 2.88/2.99 ms（4 线程 A76、SIMD、可分离双线性、reuse）、Image bit-exact 7.5 ms，
    优于参考 44 ms（`tools/npu/yolo26/results/ablation/seg_postprocess_opt.md`）。
  - **结论**：绑 A76 后阶段级 p95 64–69 ms、10 分钟 stage 长跑 0 丢帧；但采集 DQ（16.4 ms）+ EIS（1.9 ms）+ CPU 后处理（~4.6 ms）+
    3D/跟踪/发布仍需计入，典型拼装约 93–97 ms、**无余量**；完整 `av-perception` 发布 gate 归票 20 系统联调，当前未实测证明满足、不关闭票 19。
## Web 目标点/巡航点与 RViz 目标仲裁（票 15）

- 协议：`control` 可靠 JSON 新增 `nav_goal_request`（`{request_id, session_id, frame_id:"map", poses:[{x,y,yaw}]}`，请求 ≤4 KB、1–64 点、坐标有限、`yaw` 缺省 0）与 `nav_cancel_request`；结果 `nav_goal_result`/`nav_cancel_result` 带 `request_id`、`accepted`、`reason`、`nav_state`、`active_goal_id`、`waypoint_count`，按请求配对。
- 门控：operator/admin 可发，viewer 返回 `forbidden`，未认证 `unauthorized`；E-stop 锁存 `estop_latched`、未 re-arm `motion_disarmed`、非 AUTO `invalid_state`（含 `WAITING_FOR_NAV2_CANCEL`/`REMOTE`/`SAFE_STOP`）、已有活动目标或派发在途 `busy`；`nav_cancel_request` 无活动目标时返回 `invalid_state`。
- 映射：1 点 → Nav2 `NavigateToPose`，2–64 点 → `NavigateThroughPoses`（`map` 帧）；`nav_goal_result` 在 Nav2 action server 应答目标请求后才发（服务器不可用/拒绝/5 s 响应超时均配对 `accepted:false`）。
- 仲裁：`NavGoalTracker`（纯逻辑，`control/nav2/nav_goal_tracker`）跟踪两个 action 状态流与 Web 已受理目标；`NavGoalService`（node 层，`control/node/nav_goal_service`）在 `WAITING_FOR_NAV2_CANCEL`、`REMOTE`、`SAFE_STOP`、E-stop 锁存或未 re-arm 时对活动/新出现目标（含 RViz `/goal_pose`）发 `cancel_all_goals`，释放回 AUTO 后仍继续取消旧目标、不恢复它。
- 遥测回显：Web 路线受理后 `telemetry-state.nav` 写 `goal_id`、`source:"web"`、`waypoints`、`current_index`（巡航 feedback 更新）、`state`；RViz 目标 `source:"rviz"`。接管/E-stop 取消所有来源目标；无本地 Unix socket/CLI 控制入口。
- 参数：`nav_goal_frame_id`（默认 `map`）、`nav_goal_response_timeout_s`（5.0）、`nav_goal_retire_repeat_s`（0.25）、`nav_goal_pending_grace_s`（2.0），默认值唯一来源 `NavGoalServiceConfig`，未加入聚合 YAML。
- 验证：主机（VM，ROS 2 Humble）`colcon build --base-paths app/src --packages-select robot_webrtc --cmake-args -DBUILD_TESTING=ON -DROBOT_WEBRTC_DEPS_DIR=<deps>` 通过；`colcon test --packages-select robot_webrtc` 780 项 0 errors / 0 failures（136 项跳过，含 cppcheck）。新增 `test_nav_goal_protocol`(7)、`test_nav_goal_tracker`(9)、`test_nav_goal_session`(9)、`test_nav_goal_service`(3，真实 fake action server：1 点→NavigateToPose、3 点→NavigateThroughPoses、REMOTE 下 cancel-all)、`test_data_node_topics` 新增导航参数/状态流断言（共 3 项）。

## AV 音频轨道、弱网自适应与媒体观测（票 12）

- **音频轨道**：`AvWebRtcSession` 在同一 AV PeerConnection 上按 offer 的 audio m-line 创建 Opus track（mid、payload type、sendrecv/sendonly/recvonly 均从 SDP 解析，本地按相反方向建轨）。Opus RTP 时间戳由采集 SOF 的 CLOCK_MONOTONIC 按 48 kHz 派生；机器人→浏览器包由 `AudioPipeline::take_encoded_packet`（`AudioPacketPort` seam）经 `pump()` 排到所有打开音频轨的观众，浏览器→机器人 Opus 帧经 Opus depacketizer 入队，由 bridge 只对 operator/admin 且满足 PTT/全双工策略的会话调用 `push_remote_packet`。`EncodedAudioPacket.encoded_ts_mono_ns` 记录 Opus 编码完成时刻，用于音频阶段时延。`media_state.audio` 与 `audio_control_ack` 字段保持票 10 契约。
- **音画同步**：视频 90 kHz 与音频 48 kHz RTP 时间戳共用采集单调时钟；`AvRtcpReporter`（私有 `av_media_handlers.hpp`）替代默认 SR reporter，RTCP SR 的 NTP 时间戳按 RTP 时间戳对应的采集墙钟时间（capture_mono + realtime−monotonic offset）生成，使浏览器能把两轨对齐到同一采集时刻；`rtp_sync.*` 提供纯函数与 32 位回绕/NTP 编码单测。`frame_meta.rtp_timestamp` 与音频 RTP 同源。
- **av-control 协议**：新增 `ping`→`pong`（回显 t0，t1 为机器人单调毫秒）；`e2e_report` 完整解析 `jitterBuffer/decode/videoBuffer/totalPlayback/rtt/packetLoss(0..1)/fps/framesDecoded/framesDropped/reportCount` 与可选 `clockOffset/clockOffsetUncertainty/clockOffsetSamples`、嵌套 `audio{e2e,jitterBuffer,decode,playout,fps,packetsReceived,packetsLost}`（畸形字段拒绝）；`media_state` 增加 `quality_level`；新增 1 Hz `media_stats`（type/seq/timestamp_mono_ns/window_ms/quality/video/audio/ai/rtp/rtcp/browser_e2e/clock）与 `quality_level` 事件；`window_ms=5000`，各阶段 count/mean/p50/p95/p99 按最近 5 s 滑动窗口计算（不是生命周期累计）。
- **主操作员与弱网五档**：`adaptive_quality.*` 移植票 04 基准的五档表（L0 1536×864@30 4 Mbps、L1 1280×720@21 2.8 Mbps、L2 1024×576@15 2 Mbps、L3 896×512@11 1.4 Mbps、L4 768×432@10 1 Mbps）与控制器：2 s 窗口、坏样本占比 ≥30% 降一档、连续 3 好窗口且冷却 5 s 回升一档、7 s 无反馈收敛 L2 且不更深、`reportCount` 去重；手动配置重置 L0 并成为新基线。AV 节点订阅 `/robot_webrtc/control_state`（transient_local）读取 `active_controller_id`；bridge 定义主操作员 = 当前 active controller 的 operator AV 会话，否则最早加入的已认证 operator viewer；只有主操作员的 e2e_report 驱动控制器，新观众/次要 operator 不触发降档；主操作员变化/断开时 `resetFeedback`。`media_config` 由 operator/admin 触发时按控制器基线（L0）解析省略字段并调用 `on_manual_config`，应用完成后才回 ack。冷却结束后的第一个 tick 开启新的 2 s 窗口（不会拿单份报告判满窗）；bridge 按浏览器 `reportCount` 对每个会话去重，重复报告不再驱动控制器或刷新 media_stats。
- **分辨率缩放**：`av/encode/video_scaler.*` 在编码前把 EIS 输出 NV12 缩放到目标几何。板端用 RGA `improcess`（DMA-BUF 输入/输出 fd；失败时回退 CPU 并保持输出正确），无 RGA 或 host 用 CPU 双线性 Y + 最近邻 UV。`EncodeStage` 在 active encoder 配置几何与输入帧不同时缩放、保留 frame_id/采集时间/EIS/相机元数据，记录 `scale_failures` 与 `encode_submit/done` 时间；`media_config` 几何变更在 scaler 可用时生效，否则回 `resolution_change_unsupported`。
- **媒体观测**：`media_stats.*` 线程安全 collector 聚合视频阶段（`capture_to_eis/eis_to_encode/encode/encode_to_send/send_queue` 的 count/last/mean/p50/p95/p99）、音频阶段（`capture_to_encode/encode_to_send`）、AI 分支（`seg/depth/postprocess/tracking/fusion/publish`，感知票未接入时 `available:false` 且键齐全）、RTP/RTCP 计数（含 RR 的 fraction_lost/packets_lost/jitter_ms）、browser_e2e、音频 browser_e2e、clock offset±uncertainty、quality 与 audio media state。`/diagnostics` 增加 `webrtc.quality_level/quality_events/primary_session_id/active_controller_id/scaler_available/scaler_name/audio_*`、ping/pong 与每观众 audio 计数。`web/media-observation.js` 提供 `ClockOffsetFilter`（票 05/14 最小 RTT 滤波）与音频 RTP 解回绕/e2e 计算，Node 3 项测试。
- **参数**：新增 `adaptive_quality_enabled`（默认来自 `AdaptiveQualityConfig::enabled=true`）；其余默认值仍在 `AvWebRtcRuntimeConfig`/`AvWebRtcBridgeConfig`，兼容聚合 YAML 未新增参数。
- **评审修正**：新 API 统一 snake_case；`AvRtcpReporter` 的时间源改为注入的 `NowFn`（monotonic + realtime，经 `AvWebRtcSessionConfig`/`AvWebRtcBridgeConfig` 传入），SR 发送异常在回调边界捕获；修复冷却结束后的窗口起点与浏览器 reportCount 去重；media_stats 改为 5 s 时间窗口；删除未用 seam/中间函数；loopback 测试去除固定 sleep 轮询；同步开发手册 §2 模块归属与 README 私有头说明。
- **验证**：host `colcon build` + `colcon test` 52/52 通过（44 个 gtest 可执行文件共 271 cases，0 failures；cpplint/uncrustify/cppcheck/flake8 等全过）；Node web 测试 7/7。新增 `test_adaptive_quality`(11)、`test_media_stats`(6)、`test_rtp_sync`(3)、`test_video_scaler`(3 host / 4 board 含 RGA DMA-BUF)、`test_encode_stage` 增补缩放重配、`test_av_control_protocol` 增补 e2e/ping/media_stats/quality、`test_av_webrtc_runtime` 增补 control_state 解析、`test_av_webrtc_loopback`(9：真实 libdatachannel 下音频双向轨道与 PTT 门控、ping/pong、1 Hz media_stats 全段、主操作员驱动五档/新观众不触发/手动重置/交接后无反馈封顶 L2、分辨率缩放)、`test_signaling_client` 增补设备 hello 发起（修设备在 WebSocket 打开后未发 `hello` 导致一直 `hello_wait` 的问题）、`test_av_node_audio` 仍通过。
- **板端（LubanCat-5）**：`colcon build` 通过（MPP/RGA/libdatachannel/ALSA/Opus/APM 均 found）；相关 gtest（新测 + 音频 + loopback + node）通过，RGA DMA-BUF 缩放路径通过；`test_eis_calibration` 因隔离工作区路径不是 `app/src/robot_webrtc` 的既有路径假设失败（与票 12 无关）；ROS 节点级测试需在 `LD_LIBRARY_PATH` 中包含 `/opt/ros/jazzy/lib`，且运行前停掉占用音频设备的 live AV 节点。证据：`tools/webrtc/results/ticket12_board.json`、`ticket12_browser_board.json`。
- **浏览器验收（边界如实记录）**：用 VPS FastAPI 信令（VM 18000，ssh -R 映射到板端 localhost）+ 真实 `robot_webrtc_av`（`capture_enabled`/`encode_enabled` 关闭、`audio_enabled` 打开）+ Chromium 151 headless 页面 `tools/webrtc/ticket12/av_audio_acceptance.html` 实测：operator 配对成功、AV PeerConnection connected、video/audio track 均 ontrack、av-control open、收到 703 个 Opus RTP 包（18929 B，0 lost）、28 次 ping/28 pong、13 条 media_stats、5 次 audio_control ack（PTT on/off、mic_muted on/off、volume 0.4）均 ok，diagnostics 与 media_state 显示对应 audio 状态与 audio 阶段时延（capture_to_encode p50 19.99 ms、encode_to_send p50 2.68 ms）。边界：板端无相机，本次未跑真实 MPP 编码视频；板端扬声器损坏，且 headless Chromium 无音频输出 sink（audio 元素 readyState=4/paused=false 但 currentTime 保持 0、WebAudio context 未推进、totalSamplesReceived=0），因此可听播放和 browser 侧 audio e2e 数值未在本环境证明；协议/采集与 `media_stats` 对 browser audio e2e 的接收已由 loopback 合成字段覆盖，需票 16 控制台与修复后的音频硬件完成可听播放与真实 browser audio e2e 测量。

## 构建与测试

x86 开发环境使用的 `libdatachannel 0.24.1` 放在项目本地 `deps/libdatachannel/<arch>/`（当前主机为 `x86_64`），由 `tools/deps/install_libdatachannel.sh` 构建/安装，`robot_webrtc` 的 CMake 会自动查找；板端已有 `/home/cat/local` 安装可直接复用。详见 `deps/README.md`。

```bash
colcon build --base-paths app/src --packages-select robot_webrtc
source install/setup.bash
ros2 launch robot_webrtc robot_webrtc.launch.py use_av:=true use_data:=true robot_id:=robot
colcon test --base-paths app/src --packages-select robot_webrtc
```

音频的可选开发包（Opus、libwebrtc-audio-processing）不属于板端运行时；CMake 通过 `ROBOT_WEBRTC_AUDIO_DEPS_DIR` 查找项目本地前缀 `deps/audio/<arch>/usr`（也可用 `-DROBOT_WEBRTC_AUDIO_DEPS_DIR=...` 显式指定，板端 `tools/sync_build_robot_webrtc.sh` 会自动解包到隔离工作区）。本机缺少 RKNN/MPP/RGA/Opus 等可选依赖时构建仍会通过，启动日志会把缺失项标成 `missing`；没有 `/dev/video11` 时采集状态报告为不可用（`capture_enabled:=false` 可显式关闭采集）。`libdatachannel` 目前仍是 transport/control/av_webrtc 目标的编译依赖，缺失时对应目标无法构建（可选构建隔离按开发手册后续补齐）；AV 节点还依赖系统 `tf2_ros`/`tf2_msgs`（订阅 `/tf`、`/tf_static` 生成 frame_meta 位姿，`pose_enabled:=false` 可关闭）。

单元测试覆盖 `FrameMeta`、`FramePool`（引用计数、watchdog、隔离、优先级与 18,000 帧无泄漏）、`CapturePipeline`（节拍、慢消费者不阻塞、池耗尽）、`DebugTap` 与 NV12→RGB8 转换；板端验证记录见票 07。

控制面由 `test_control_arbiter`（状态机、接管超时、租约与 deadman）、`test_nav_cancel_tracker`（双 action 取消闸门：拒绝/终态/超时）、`test_control_protocol`（事件解析与答复编码）、`test_control_session`（鉴权、角色、吊销）、`test_motion_frame`、`test_session_token`、`test_signaling_client`、`test_webrtc_data_session` 覆盖；`test_data_channel_loopback` 用真实 libdatachannel 在回环上跑通通道与 token 握手；`test_data_node_topics` 起真实节点验证 `/cmd_vel_selected`、`/robot_webrtc/control_state` 的命名、E-stop 闸门与遥测的 transient_local 送达。

## VPS 信令与 Web 开发栈

`deploy/vps/` 提供 Docker Compose 开发栈，部署与验证命令见 `deploy/vps/README.md`；控制台静态资源位于仓库根 `web/`，由 Caddy 同源提供 HTTPS/WSS。
