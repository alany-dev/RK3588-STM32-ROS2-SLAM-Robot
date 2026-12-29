# 票 22 硬件失效检测、软件兜底与进程托管验收

## 实现位置

- 统一降级词汇/阈值/30 s 探测 + 指数退避 + 2 健康窗口回切/人工 hold-retry-auto：
  `common/fallback/degradation.*`。
- 采集：`av/capture/v4l2_capture.*` 新增 V4L2 MMAP + CPU 拷贝兜底，
  `av/node/av_node.cpp` 在 DQBUF 连续 3 次/1.0 s 无帧/ENOENT/ENODEV 时切换
  MMAP，30 s 探测 DMABUF 原路径并需 2 个 1 s 健康窗口回切；MMAP 也失败则停流
  并周期性重试。
- ISP/3A：`av_node` 每秒检查 `rkaiq_3A_server`，挂掉后按 2/5/10 s 退避重启
  `rkaiq_3A.service` 最多 3 次；原始采集仍可用时保留采集并报
  `isp_3a_unavailable`，部署需安装 `deploy/board/robot_webrtc_rkaiq.sudoers`。
- RGA：`av/encode/video_scaler.*` 连续 3 次失败或单次 ≥1 s 超时切 CPU，
  30 s 探测/指数退避/2 健康窗口回切；诊断 `encode.scaler_*`。
- EIS：默认 GPU 重试 30 s，人工 hold/retry/auto 接口
  `EisStage::apply_manual_action`；旁路原因仍由既有 `EisController` 统一决定。
- MPP → 软件 H.264：新增 `av/encode/x264_video_encoder.cpp`（FFmpeg libavcodec
  libx264，Constrained Baseline，A55 绑定）与 `EncodeStage` 主/备切换
  （初始化失败、put 连续 3 次失败、编码 1 s 超时；默认档 768×432@15 2 Mbps，
  负载高时降 640×360@20 1.5 Mbps；30 s 探测/退避/2 健康窗口回切；hold/retry/auto）。
- RKNN：`av/perception/perception_stage.cpp` 连续 3 次推理失败或单次 2 s 超时
  触发降级梯级，保留 5 fps→关深度→停 AI；`apply_manual_action` 支持 hold/retry/auto。
- 音频：`av/audio/audio_pipeline.cpp` 在 plughw 兜底时按 30 s/指数退避探测
  hw 主路径，2 个健康窗口回切；AEC 失败保持半双工；hold/retry/auto。
  （CPU 推理 opt-in 需票 25 提供经实测的 ONNX/CPU 模型；本票只保留手动
  retry/hold 和 `ai_disabled`/降级梯级口径。）
- 观测：AV `/diagnostics` 上报 `degrade.services.{capture,isp,rga,eis,mpp,rknn,audio,webrtc}`、
  `degrade.count`、`degrade.<i>.{reason,service,since_ts,last_error,recovery_action,manual_hold}`；
  Data `telemetry-state` schema v2 的 `health.services.*` 与
  `degraded_reason[]`；AV 诊断 >3 s 未到自动报 `av_offline`。
- 人工操作：Web 按钮 → `control` 通道 `media_action_request`（operator/admin；
  `action=hold|retry|auto`、`target=all|<stage>`）→ Data 发布
  `/robot_webrtc/av/degradation_command` → AV 应用并回传
  `media_action_result`；浏览器通过下一次 telemetry-state 看到 `manual_hold`。
- systemd：`deploy/board/robot_webrtc_{data,av}.service`（Data 先于 AV，
  `Restart=on-failure`、`RestartSec=2`、60 s/5 次），`run_{av,data}.sh`，
  `check_ffmpeg_libx264.sh` 作为 AV `ExecStartPre` 与部署门禁。

## 板端执行

```bash
bash tools/sync_code_to_board.sh --sync-only
ssh cat@192.168.188.6 'cd /home/cat/work/robot-webrtc && source /opt/ros/jazzy/setup.bash && \
  colcon build --base-paths src --packages-select robot_webrtc \
  --cmake-args -DBUILD_TESTING=ON -DROBOT_WEBRTC_AUDIO_DEPS_DIR=$PWD/audio-deps && \
  export LD_LIBRARY_PATH=/home/cat/local/lib:/opt/ros/jazzy/lib:$PWD/audio-deps/usr/lib/aarch64-linux-gnu:$LD_LIBRARY_PATH && \
  ctest --test-dir build/robot_webrtc --output-on-failure -R "test_degradation|test_encode_fallback|test_x264_encoder|test_audio_pipeline|test_eis_stage|test_perception_stage|test_telemetry_state|test_telemetry_publisher|test_control_protocol|test_control_session"'
```

故障注入矩阵（真实 AV 节点 + 独立 Data 进程：MPP→x264、RGA→CPU、capture
DMABUF→MMAP、人工 hold/retry/auto，校验 Data 进程与 `control_state` 在全部 AV
故障期间不重启不中断；另跑 ISP/audio/EIS/RKNN 配置故障 profile；
`--soak-seconds 600` 做 10 min 稳定性）：

```bash
ssh cat@192.168.188.6 'cd /home/cat/work/robot-webrtc && source /opt/ros/jazzy/setup.bash && \
  source install/setup.bash && export LD_LIBRARY_PATH=/home/cat/local/lib:$LD_LIBRARY_PATH && \
  python3 tools/webrtc/ticket22/fault_injection_acceptance.py \
  --output tools/webrtc/ticket22/results/fault_injection_board.json [--soak-seconds 600]'
```

Web 降级面板（真实页面 + debug hooks，无需信令）：

```bash
ssh cat@192.168.188.6 'cd /home/cat/work/robot-webrtc && python3 \
  tools/webrtc/ticket22/console_degradation_acceptance.py \
  --output tools/webrtc/ticket22/results/console_degradation_board.json'
```

systemd/部署门禁（静态校验 + 部署门禁；`--user-live` 用用户态 systemd 对改写
路径后的同名单元跑真实启停/自动重启/Data 先于 AV；`--live` 需要板端 root 安装
到系统目录后对真实系统单元执行同一套启停检查）：

```bash
ssh cat@192.168.188.6 'cd /home/cat/work/robot-webrtc && \
  bash tools/webrtc/ticket22/systemd_check.sh --user-live --output tools/webrtc/ticket22/results/systemd_board.json'
# 安装单元后（root）：sudo bash tools/webrtc/ticket22/systemd_check.sh --live --output .../systemd_live_board.json
```

10 min 稳定性要求：故障注入矩阵结束后 `--soak-seconds 600` 期间 AV 进程存活、
RSS/fd 无持续增长、编码帧数持续增加。
