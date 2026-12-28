# 票 21 时延测量、可观测性与物理对照验收

本目录保存票 21 的浏览器端验收驱动与证据摘要。测量实现位于：
- AV 侧：`app/src/robot_webrtc/include/robot_webrtc/av/webrtc/media_stats.hpp`、`av_control_protocol.*`、`av_webrtc_session.cpp`、`av_webrtc_bridge.cpp`、`src/av/node/av_node.cpp`、`src/av/perception/perception_{stage,processor}.cpp`。
- Web 侧：`web/media-observation.js`（时钟滤波、rVFC RTP 反算、分位汇总）、`web/latency-panel.js`（面板纯逻辑）、`web/console-app.js`（rVFC 采样/回传/渲染）、`web/perception.js`（Δ_align 直接由 rVFC rtpTimestamp 计算）、`web/index.html`/`web/style.css`。
- 工具：`tools/webrtc/latency/physical_compare.py`（240 fps 物理对照分析器）与 `physical_compare_test.py`。

## 1. 板端主机测试

同步与构建：
```bash
bash tools/sync_code_to_board.sh --sync-only
ssh cat@192.168.188.6 'cd /home/cat/work/robot-webrtc && source /opt/ros/jazzy/setup.bash && \
  colcon build --base-paths src --packages-select robot_webrtc \
  --cmake-args -DBUILD_TESTING=ON \
  -DROBOT_WEBRTC_AUDIO_DEPS_DIR=/home/cat/work/robot-webrtc/audio-deps'
```
相关测试（见 `tools/webrtc/results/ticket21_latency_board.json`）：
```bash
ssh cat@192.168.188.6 'cd /home/cat/work/robot-webrtc && source /opt/ros/jazzy/setup.bash && \
  export LD_LIBRARY_PATH=/opt/ros/jazzy/lib:/home/cat/work/robot-webrtc/audio-deps/usr/lib/aarch64-linux-gnu:$LD_LIBRARY_PATH && \
  ctest --test-dir build/robot_webrtc --output-on-failure -R \
  "test_media_stats|test_av_control_protocol|test_perception_processor|test_perception_stage|test_av_webrtc_loopback|test_av_webrtc_runtime"'
```

新增/扩展覆盖：
- `test_media_stats`：35 帧只保留最近 30 帧帧表、send_queue/send 段、browser e2e 样本 5 s 滚动窗口 p50/p95/p99 与过期，以及 240 fps 5 s（1200 样本）窗口不被容量截断。
- `test_av_control_protocol`：`e2eMs/e2eSamples` 解析（512 样本上限接受、513 拒绝）与畸形拒绝、AI 全分段/total/TTL 丢弃字段、30 帧帧表紧凑编码整条 <8 KB。
- `test_av_webrtc_loopback`：真实 libdatachannel 回环上主操作员上报 `e2eMs/e2eSamples` 后 `media_stats` 携带 `browser_e2e.e2e_ms` 分位、`send`/`send_queue` 与 `frames` 帧表、AI 新分段键。
- `test_perception_processor`：真实处理链输出的 p99、postprocess/fusion 合并段，以及无 3D 融合帧不伪造 fusion 样本。
- Web `node --test web/*.test.mjs`：78/78 通过（含新 `latency-panel.test.mjs` 4 项、`media-observation` RTP 回绕反算/样本汇总/512 批量回传/5 s 窗口辅助、`perception` rVFC 直接 Δ_align 与负值钳 0）。

## 2. 合成注入（30 fps, x264, libdatachannel）

板端构建与运行 `tools/webrtc/latency/latency_probe.cpp`（独立测试发布端，与票 05 相同链路）。**通过 ±10 ms 的合成注入证据**是票 05 的 settle 后阶梯 run（`tools/webrtc/latency/results/injection_summary.json`，6 个注入档最大 |均值误差| **3.258 ms**）以及本次同机短阶梯诊断 `0:40,50:40,100:40`（`tools/webrtc/results/raw/ticket21_diag30_stepped.json`）：

| 注入档 | n | e2e 均值 ms | 相对 0 档均值误差 ms | 相对 0 档中位数误差 ms |
|---|---|---|---|---|
| 0 | 194 | 40.362 | — | — |
| 50 | 1100 | 94.819 | **+4.458** | −0.438 |
| 100 | 2408 | 137.070 | **−3.291** | −2.611 |

本次 10 分钟连续运行（`--schedule "0:180,50:180,100:240"`，viewer 645 s、warmup 8 s、settle 5 s；`tools/webrtc/results/raw/ticket21_soak.json` + `.summary.json`）完成 18,727 个 e2e 样本（rVFC 19,221 / frame_time 19,343），时钟不确定度 **0.714 ms**（min RTT 0.8 ms），fps/样本数稳定、无丢帧异常，可重复性与开销通过：

| 注入档 | n | e2e 均值 ms | e2e p50 ms | 相对 0 档均值误差 ms | 相对 0 档中位数误差 ms |
|---|---|---|---|---|---|
| 0 | 4238 | 48.162 | 49.880 | — | — |
| 50 | 5246 | 78.444 | 78.397 | **−19.718** | −21.483 |
| 100 | 9243 | 137.684 | 137.773 | **−10.478** | −12.107 |

**如实记录边界**：这条 10 分钟 run 在 50/100 ms 档没有通过 ±10 ms。分解显示探针端 `send_ms` 均值 5.982 → 55.690 → 105.688 ms（相对 0 档 +49.708 / +99.706 ms，注入实际均值 50.420 / 100.519 ms，机器人侧注入准确）；偏差来自浏览器侧 `expectedDisplayTime` 显示调度吸收了部分延迟（`send_ms` 到 e2e 的浏览器呈现等待约 42.2 → 22.8 → 32.0 ms，30 fps 与 60 Hz headless 刷新/抖动缓冲相位在长时运行中发生切换）。另一次相同 10 分钟试跑得到同向 −21.4 / −12.2 ms，加/不加 `--disable-dev-shm-usage` 结果相近，不是该开关单独造成。因此：**票 05 的短时阶梯验收与本次 30 fps 短阶梯诊断通过注入误差；10 分钟长时 run 仅作为稳定性/开销/时钟不确定度证据，不能宣称长时注入误差已稳定 ≤±10 ms**；生产链路报告的是同一 e2e 估算口径，真正 30 fps 长时测量需按浏览器呈现调度误差界解释，或改用 240 fps 物理对照。

**60 fps 10 分钟长跑（与 30 fps 同口径、同一阶梯 schedule，`tools/webrtc/results/raw/ticket21_soak60.json` + `.summary.json`）**：viewer 640 s、35,039 个 e2e 样本（rVFC 36,029 / frame_time 38,387），时钟不确定度 **0.633 ms**（min RTT 0.8 ms）；探针注入实际均值 50.309 / 100.343 ms。60 fps 下帧律与 60 Hz 呈现节拍同相，注入延迟被完整量回：

| 注入档 | n | e2e 均值 ms | e2e p50 ms | 相对 0 档均值误差 ms | 相对 0 档中位数误差 ms |
|---|---|---|---|---|---|
| 0 | 8152 | 29.793 | 30.036 | — | — |
| 50 | 10036 | 80.816 | 80.048 | **+1.023** | +0.012 |
| 100 | 16851 | 131.887 | 130.049 | **+2.095** | +0.013 |

**测量开销（60 fps 10 min）**：`instrumentation_us` mean **199.6 µs/帧 = 0.200 ms/帧 < 0.5 ms/帧**，p50 17 µs、p95 647 µs（同样包含 `sendFrame` 上界）；x264 640×360 单帧 p50 **4.219 ms**。

**第二次同配置 60 fps 10 分钟重复**（`tools/webrtc/results/raw/ticket21_soak60b.json` + `.summary.json`）：viewer 640.0 s、34,194 个 e2e 样本（rVFC 35,166 / frame_time 38,390），时钟不确定度 **0.622 ms**，注入实际均值 50.327 / 100.325 ms；0/50/100 档 e2e 均值 32.790 / 83.058 / 132.872 ms，相对 0 档均值误差 **+0.269 / +0.083 ms**、中位数误差 +0.015 / −0.011 ms，全部 ≤±10 ms；`instrumentation_us` mean 179.4 µs/帧 = 0.179 ms/帧，x264 p50 4.651 ms。
结论：10 分钟长时合成注入在 60 fps 下两次重复均通过 50/100 ms ±10 ms 验收；30 fps 长时 run 的偏差保留为 headless 显示调度边界记录，不作为通过证据。

**测量开销（10 min，30 fps，probe 两处钩子合计，含 `sendFrame`+入队，上界）**：`instrumentation_us` mean **274.7 µs/帧 = 0.275 ms/帧 < 0.5 ms/帧**，p50 19 µs，p95 916 µs（p95 超 0.5 ms 因钩子包含 `sendFrame` 本身；纯插桩远小于此，与票 05 结论一致）。编码 x264 640×360 单帧 p50 5.013 ms。

复现命令：

```bash
# 板端（代码经 tools/sync_code_to_board.sh 同步后）
cd /home/cat/work/robot-webrtc/tools/webrtc/latency
g++ -std=c++17 -O2 -Wall -Wextra -I. -I../src \
  $(PKG_CONFIG_PATH=/home/cat/local/lib/pkgconfig pkg-config --cflags libavcodec libavutil) \
  -o /tmp/latency_probe_t21 latency_probe.cpp -L/home/cat/local/lib \
  -Wl,-rpath,/home/cat/local/lib -ldatachannel \
  $(PKG_CONFIG_PATH=/home/cat/local/lib/pkgconfig pkg-config --libs libavcodec libavutil) -lpthread
/tmp/latency_probe_t21 --web-root ./web --results-dir /tmp/t21_latency_soak/results \
  --ws-port 18092 --http-port 18093 --schedule "0:180,50:180,100:240" \
  --ai-ms 160 --seconds 690 --fps 30 --gop 30 --name t21_soak --bind 127.0.0.1 \
  --summary /tmp/t21_latency_soak/results/t21_soak.summary.json &
/usr/lib/chromium/chromium --headless=new --no-sandbox --disable-gpu \
  --no-first-run --autoplay-policy=no-user-gesture-required --allow-loopback-in-peer-connection \
  --user-data-dir=/tmp/t21_soak_profile \
  "http://127.0.0.1:18093/viewer.html?auto=1&seconds=640&name=t21_soak&ws_port=18092&http_port=18093&warmup=8&settle_ms=5000"
```

结果文件（已取回本机）：`tools/webrtc/results/raw/ticket21_soak.json`（viewer）、`ticket21_soak.summary.json`（probe）、`ticket21_diag30_stepped.json`/`.summary.json`。机器摘要见 `tools/webrtc/results/ticket21_latency_board.json`。

## 3. Web 时延面板板端浏览器验收

`console_latency_acceptance.py` 在板端 Chromium 151 headless 中打开真实 `web/index.html?debug=1`，用 debug 钩子喂入合成 `media_stats`/`telemetry-state`（不伪造机器人硬件数据），校验 DOM 渲染：
- e2e p95=250 ms → 文本含 `p95 250.00` 且 class=`latency-warn`（黄）；
- e2e p95=350 ms → class=`latency-danger`（红）；p95=120 ms → `latency-ok`（绿）；
- AI 分支显示 dispatch/seg_prepare/seg/depth_prepare/depth/join/postprocess/tracking/fusion/compensation/publish/total 分段与 TTL 丢弃；把 AI total p95 设为 999 ms 时，e2e 文本仍只显示 250 ms（口径不混）；
- 音频机器人分段与浏览器音频 e2e 分列；控制时延从 telemetry.vehicle 读取并明确标注独立口径；
- 最近 30 帧明细表渲染（#100…#129，c→eis 2.50 ms、enc 8.00 ms 等）；
- AI 不可用显示“未启用或未上报（不计入视频 e2e）”；浏览器 console errors=0。

结果：`tools/webrtc/ticket21/results/latency_panel_board.json`（`passed: true`，4 个检查组）。`console_latency_acceptance.py` 也支持 `--attach-cdp` 连接已启动的板端 Chromium；新建 Chromium 时使用 `--disable-dev-shm-usage --no-first-run` 并等待 DevTools/HTTP 就绪。板端实测使用 `--attach-cdp --cdp-port 9232`（板端先启动的 headless Chromium 151.0.7922.169）完成。

## 4. 240 fps 物理对照：工具与实拍边界

分析器：`tools/webrtc/latency/physical_compare.py`；自测：`python3 -m unittest tools/webrtc/latency/physical_compare_test.py` **5/5 通过**（N=30 ±1 帧内达标、误差 >1 帧失败、N<30 不通过、曝光/扫描修正量、非法输入拒绝）。输入格式与门限见 `tools/webrtc/latency/README.md` 及分析器 docstring。

**硬件状态与仍缺项（2026-12-28 16:22 板端复核）**：
- 板端相机/IMU 已通过设备树恢复：U-Boot 不应用 uEnv 的 dtoverlay，12-21 镜像更新把 DTB 还原成全部 CSI/DSI/HDMI/DP disabled 的 stock DTB；使用 `targets/lubancat-5/cam-imu/install_cam_imu_dtb.sh` 的离线合并方式（并合并 hdmi0-vp0/dp0-vp1/hdmi1-vp2）写入 `/boot/firmware/dtbs/rockchip/rk3588-lubancat-5.dtb`（备份 `/home/cat/work/robot-can-gateway/artifacts/cam-imu/pre-cam-imu-20261228-162238/`）后重启。IMX415 在 i2c-1 0x1a 被识别（`/dev/video11 rkisp_mainpath`，rkaiq_3A active）；MPU6050 在 i2c-3 0x68 可直读（`/dev/i2c-3` root:cat，mpu6500 内核驱动已黑名单）；display-subsystem 现在可绑定（`/dev/dri/card0`），但 DP-1/HDMI-A-1/HDMI-A-2 均 disconnected（板上没有接显示器）。
- 真实硬件冒烟（`robot_webrtc_av` 18 s，`streaming=false audio_enabled=false perception_enabled=false`）：capture accepted=450（30 fps）、EIS bypass reason=calibration_incomplete、`imu_hz≈359–364`、MPP 编码 frames=450（key=25，drop_in=0，p50 6.03 ms / p95 7.446 ms）；证据 `tools/webrtc/ticket21/results/camera_imu_bringup_board.json`。
- **仍未完成**：没有外部 240 fps 高速相机、同框屏幕/补光灯同步实拍素材或录像，且板上无物理显示器输出，因此**没有真实 240 fps 观测可用于物理对照**，不能把分析器自测或合成注入当作物理对照达标；±1 帧（约 ±4.17 ms）的真实物理误差结论与 30 次实拍中位数/IQR 缺失，需要外部 240 fps 相机按票 05 方案实拍后把 `led_event_frame/display_event_frame/estimated_e2e_ms` 输入分析器。
