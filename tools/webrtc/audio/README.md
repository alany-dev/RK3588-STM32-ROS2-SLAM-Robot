# 音频基准：ES8388/ES8323 直接 ALSA 全双工、Opus、AEC 与环回延迟

票 03（ALSA 双向音频与 AEC 基准）的板端基准工具与结论。所有数字来自 LubanCat-5（RK3588，Linux 6.1.172，aarch64，Ubuntu 24.04.5）板载声卡 card 0 `rockchipes8388`（驱动 `rockchip-es8388`，DAI `dailink-multicodecs ES8323 HiFi-0`，I2C 设备 `es8388`；票面写 ES8323，代码/驱动侧标识为 es8388）的 `hw:0,0`，原始 JSON 在 `tools/webrtc/results/raw/audio_*.json`。

## 结论速览（回填票 10 / spec）

| 项目 | 结论 |
|---|---|
| 设备 | 直接 ALSA `hw:0,0`（`hw:CARD=rockchipes8388,DEV=0`），不经过 PulseAudio/PipeWire |
| 格式 | 48 kHz S16_LE，**硬件只支持 2 声道**（mono 打开返回 EINVAL）；应用层开 2 声道再下混为单声道送 Opus |
| period / buffer | 20 ms（960 帧）/ 80 ms（3840 帧，4 periods），10 ms / 40 ms 也可用 |
| 全双工 | 10 s / 500 periods 0 xrun，最大块耗时 23.3 ms，平均 20.0 ms |
| 启动序列 | 先向播放流预填充 4 个 period 静音，再 `snd_pcm_start` 采集；不预填充会周期性 playback underrun |
| xrun 恢复 | 注入 0.6 s 采集/播放停顿 → 各 1 次 xrun，`snd_pcm_recover(err, 1)` 成功 2/2，恢复后 RUNNING |
| `plughw` 回退 | `plughw:0,0` 接受 mono/stereo 48 kHz S16_LE，period 960 / buffer 3840，2–3 s 全双工 0 xrun；基准工具用独立子命令验证，自动回退（先开 `hw:0,0` 失败再开 `plughw:0,0`）留给票 10 实现 |
| Opus | 20 ms / 32 kbps / mono / complexity 5 / FEC on / DTX off；包长 48–129 B（平均 81.97 B），算法延迟约 13.1 ms |
| AEC/NS/AGC | libwebrtc-audio-processing 0.3.1 初始化成功；声学回环 ERLE 43.15 dB（full）、41.0 dB（PTT），off 基线 0 dB |
| 环回延迟 | 写播放→采到同一样本：20 ms/80 ms 下 81.2 ms（3898 样本）；10 ms/40 ms 下 41.2 ms（1978 样本）；即 4 period 缓冲 + 约 1.2 ms 编解码/声学 |
| 半双工兜底 | 策略在 `audio_policy.hpp` 的 `AudioDegradeState`：AEC 不可用且播放进行中时静音麦克风，播放结束放开；本票只验证了 `Capture Mute`（26）能静音采集，未实现 AEC 失败自动切换（票 10 接入）；PTT 方向独立 |

## 目录

- `audio_bench.cpp` — 板端基准工具（hw/duplex/xrun/plughw/mixer/opus/aec/latency），输出 JSON 到 stdout。
- `audio_json.hpp` — 极简 JSON 序列化（无第三方依赖）。
- `audio_policy.hpp` / `audio_policy_test.cpp` — 音量映射与半双工兜底状态机，宿主机可编译测试。
- `tools/webrtc/results/raw/audio_*.json` — 原始测量结果；`audio_mixer_effects.txt` 是 mixer 开关对声学回环幅度的扫描记录。

## 构建与运行（板端）

板端运行库：`libasound2t64`、`libopus0 1.4`、`libwebrtc-audio-processing1 0.3.1`。头文件不随运行时安装，可用 `apt-get download libopus-dev libwebrtc-audio-processing-dev` 后 `dpkg-deb -x` 解包到本地 `deps/`，无需 root：

```bash
g++ -std=c++17 -O2 -DWEBRTC_POSIX \
  -I deps/usr/include -I deps/usr/include/webrtc_audio_processing \
  audio_bench.cpp \
  -L deps/usr/lib/aarch64-linux-gnu -lwebrtc_audio_processing -lopus -lasound -lm \
  -o audio_bench
LD_LIBRARY_PATH=deps/usr/lib/aarch64-linux-gnu ./audio_bench <command>
```

宿主机（VM）上跑策略单测：`g++ -std=c++17 -O2 audio_policy_test.cpp -o /tmp/audio_policy_test && /tmp/audio_policy_test`。

子命令：

| 命令 | 说明 |
|---|---|
| `hw` | 枚举 `hw:0,0` / `plughw:0,0` 的声道、采样率、48 kHz S16_LE 1/2 声道配置结果 |
| `duplex [秒] [trace] [stall_c 秒] [stall_p 秒]` | 48 kHz 立体声全双工，4 period 预填充启动，统计 xrun 与块耗时 |
| `xrun [秒] [停顿秒] [capture\|playback]` | 在 block 40 注入停顿，验证 `snd_pcm_recover` |
| `plughw <声道> [秒]` | `plughw:0,0` 全双工 |
| `mixer` | 用 snd_mixer 枚举简单控件、范围、当前值；列出 /dev/snd 节点权限 |
| `opus` | Opus 20 ms 编码/解码，包长与往返 SNR |
| `aec [秒] [delay_ms] [full\|ptt\|off]` | 声学回环（扬声器放 1 kHz+1.5 kHz 音，麦克风收回）过 APM，测 ERLE |
| `latency <period> <blocks>` | 播放 PRN 噪声脉冲，采集端互相关测写→采延迟 |

## 硬件与权限

- 声卡：card 0 `rockchipes8388`（`rockchip-es8388`），DAI `dailink-multicodecs ES8323 HiFi-0`，`/proc/asound/pcm` 为 `00-00 ... playback 1 : capture 1`。
- `hw:0,0`：S16_LE / S24_4LE，8000–96000 Hz，`channels_min = channels_max = 2`，period 32–65536，buffer 64–131072。mono 打开报 `Invalid argument`；**不要**为此改走 `plughw`，开 2 声道软件下混即可。
- `plughw:0,0`：接受 1–10000 声道、4000–4294967295 Hz，mono/stereo 48 kHz period 960 / buffer 3840 均可用。作为硬件不匹配时的回退。
- `/dev/snd/{controlC0,pcmC0D0c,pcmC0D0p,timer}` 均为 `crw-rw----+ root audio`（0660 + ACL），服务用户必须在 `audio` 组（板端 `cat` 在 27(audio)）。无需 root。
- 板端用户会话里 `pipewire`/`pipewire-pulse`/`wireplumber` 在跑并占用 `controlC0`，但直接打开 `hw:0,0` PCM 不受影响；`aplay -L` 的 default 指向 PulseAudio，所以代码和脚本必须显式写 `hw:0,0`，不能依赖 default。本基准全程未停这些服务，证明直连 ALSA 不依赖它们。

## 启动序列与 xrun

- `sw_params` 默认 `start_threshold = 1`，第一次 `writei` 就会启动播放；采集和播放同时启动时，若播放缓冲为空，写入会周期性返回 `-EPIPE`（不预填充的探针在 4 s 内 100/200 次 underrun）。
- 正确做法：打开并配置两路 PCM → 向播放流写 4 个 period 静音（80 ms）→ `snd_pcm_start` 采集（播放已由第一次写启动）→ 进入读写循环。10 s 测试 0 xrun。
- xrun 处理：`snd_pcm_recover(pcm, err, 1)` 返回 0 后重新预填充播放（4 period）并 `snd_pcm_start`。注入 0.6 s 停顿的实测：采集侧 1 次 xrun、播放侧 1 次 xrun，`recover_ok = 2`、`recover_fail = 0`，结束后两路均为 RUNNING（state 3）。连续 recover 失败时应关闭并重开 PCM（票 10 的恢复路径）。
- `snd_pcm_link` 返回 `-77`（不支持），采集/播放不能硬件链接，按上面顺序软件启动。

## Mixer 控件

用 `snd_mixer_attach("hw:0")` 枚举到 50 个简单控件。产品用到的：

| 简单控件 | numid | 类型/范围 | 默认 | 说明 |
|---|---|---|---|---|
| Speaker | 42 | bool | on | DT 路由里没有 Speaker，实测开关对声学回环无影响 |
| Headphone | 41 | bool | off | 同上 |
| Main Mic | 43 | bool | on | 关闭后左声道采集仍为 88（该开关未门控当前采集路径） |
| Headset Mic | 44 | bool | off | 无影响 |
| Capture Mute | 26 | bool | off | on 后采集静音（L/R rms 0.8） |
| PCM | 31 | int 0..192，0.5 dB/step，0 dB@192 | 192 | 播放音量，实测 20 → 回环 4.7，0 → 3.9（静音） |
| Output 1 / Output 2 | 34 / 35 | int 0..33，1.5 dB/step，+4.5 dB@33 | 27 | 播放输出级，0 → 3.5（静音） |
| Left Channel / Right Channel | 27 / 28 | int 0..8，3 dB/step | 3 | 采集增益，8 → 回环 512 |
| Capture Digital | 25 | int 0..192，0.5 dB/step | 192 | 0 → 采集静音 |
| ADC Data Select | 36 | enum Left Right / Left Left / Right Right / Right Left | Left Right | 设 Left Left 后左右声道都拿到左 ADC（可当单声道源） |
| ALC Capture Function | 16 | enum Off/Right/Left/Stereo | Off | Stereo 时回环减半（AGC 生效） |
| Left/Right Mixer Playback Switch | 51 / 53 | bool | on | 关闭即切断播放到输出的通路（回环静音） |

注意简单控件名与 raw 名不同：`PCM`（不是 `PCM Volume`）、`Output 1`（不是 `Output 1 Playback Volume`）、`Left Channel`（不是 `Left Channel Capture Volume`）；`amixer -c 0 sset 'PCM' 40%` 可用，`amixer -c 0 set 'PCM Volume'` 失败。代码里用 snd_mixer 的简单控件名。

实测结论：真正控制可听输出的是 PCM、Output 1/2 和 Left/Right Mixer Playback Switch；Speaker/Headphone 开关在这个 DT 路由下不改变回环幅度。采集静音用 Capture Mute（或 Capture Digital=0），采集增益用 Left/Right Channel。音量百分比到 raw 的映射在 `audio_policy.hpp`：按线性幅度百分比换算 dB（40% → PCM raw 176，即 -8 dB；直接线性映射 raw 会落到 -57 dB，不可用）。

## AEC / NS / AGC（libwebrtc-audio-processing 0.3.1）

配置：`Config` 开 `DelayAgnostic(true)` + `ExtendedFilter(true)`；`echo_cancellation()->Enable(true)`、`kModerateSuppression`；`noise_suppression()->Enable(true)`、`kModerate`；`gain_control()->Enable(true)`、`kAdaptiveDigital`、`set_target_level_dbfs(3)`；`high_pass_filter()->Enable(true)`；`Initialize(48000, 48000, 48000, kMono, kMono, kMono)` 返回 0。

两个必须注意的 API 细节（踩坑记录）：

1. **必须在 `Initialize()` 之前 Enable 各模块**。0.3.1 只在初始化时装配已启用的子模块；Initialize 之后再 `Enable(true)`，AEC 实际不生效，输出恒为 0。
2. **每帧 `ProcessStream()` 之前都要 `set_stream_delay_ms(delay)`**。只在初始化后设一次时，第二帧起 `ProcessStream` 返回 `-11`（BAD_DATA），输出保持 0。

声学回环测量（20 ms 周期，播放 1 kHz + 1.5 kHz 音 120 块 = 2.4 s，采集左声道送 APM，APM 帧 480 样本）。`ptt` 模式用非重叠的远端发声窗口和近端 500 Hz 模拟语音窗口来模拟按讲（PTT）时序，没有真实 PTT 状态机：

- `full`：echo in rms 0.00656 → out 4.56e-05，**ERLE 43.15 dB**（逐块 24.3–50.6 dB），`process_rc_bad = 0`。
- `ptt`：先只放远端正弦（测回声），再只近端说话（0.05 幅度 500 Hz，不重叠）→ ERLE **41.0 dB**；近端语音 0.0354 → 0.0776（AGC 放大，本地语音保留）。
- `off`：直通，ERLE 0 dB（基线）。
- 最终测量调用 `set_stream_delay_ms(190)`（保守值，DelayAgnostic 模式对偏移不敏感），而实测写播放→采集环回是 81.2 ms；ERLE 仍达 43 dB。票 10 应从实测的 81 ms 起调，再叠加远参考相对播放时刻的额外缓冲（如浏览器抖动缓冲 60 ms、解码/排队），并依赖 DelayAgnostic 跟踪漂移。APM 自己的 `GetDelayMetrics` 在 full/ptt 给出 median -4 ms / std 0（off 模式未启用 AEC 时为 -1/-1），与实测 81.2 ms 不符，不可依赖。`stream_has_echo` 在录音窗口结束时为 false，因为该帧已无回声，不代表整个会话没有回声。
- 单帧 CPU 开销未单独测（本票未要求）；AEC 处理 8 s 实时数据未丢帧。

半双工兜底：`audio_policy.hpp` 的 `AudioDegradeState` 在 `aec_available=false` 且 `playback_active=true` 时返回 `mic_muted=true`，有宿主机单测。票 10 实现时在播放期间置 `Capture Mute`（26）或在采集端丢弃数据，播放空闲后恢复；PTT 的浏览器→机器人方向独立开关，不受此门控影响。AEC 初始化失败即上报 `degraded`。本票的 `aec` 子命令只测 APM 行为，未接这个状态机。

## Opus

`opus_encoder_create(48000, 1, OPUS_APPLICATION_VOIP)`；`SET_BITRATE 32000`、`SET_COMPLEXITY 5`、`SET_INBAND_FEC 1`、`SET_DTX 0`、`SET_SIGNAL VOICE`、`SET_PACKET_LOSS_PERC 10`。20 ms 帧 960 样本。100 帧实测包长 48–129 B，平均 81.97 B；解码往返 SNR 11.48 dB（含 Opus 算法延迟约 628 样本 = 13.1 ms，比较时做了滞后对齐）。

## 环回延迟

PRN 噪声脉冲（0.3 幅度，40 块）经扬声器→麦克风，采集左声道与写入流做归一化互相关：

| period / buffer | 测得 lag | 相关度 |
|---|---|---|
| 10 ms / 40 ms | 1978 样本 = 41.21 ms | 0.383 |
| 20 ms / 80 ms | 3898 样本 = 81.21 ms | 0.381 |

两种配置都等于 **4 个 period 的预填充缓冲 + 1.2 ms**，说明环回延迟主要由播放缓冲决定，编解码 + 声学 + 采集侧合计约 1.2 ms。之前用单频音测到的约 190 ms 是周期相关峰的歧义（1 kHz 音每 1 ms 一个峰），以 PRN 结果为准。

对票 10 的含义：板端采集→Opus→播放的固定延迟约 20 ms（采集块）+ 13 ms（Opus 算法）+ 80 ms（播放缓冲）+ 1.2 ms ≈ 115 ms；浏览器端另有 60 ms 抖动缓冲。局域网 p95 ≤200 ms 的预算里板端部分占大头，若需压低可把播放缓冲降到 2 period（40 ms），但本票未验证 2 period 的 xrun 表现，默认仍用 20 ms / 80 ms。

## 未覆盖 / 边界

- 未停 PipeWire 服务验证“服务停止后”的行为；已验证直接 `hw:0,0` 打开不依赖它们（服务在跑时 PCM 正常）。
- 未测 10 分钟连续运行（票 10 的验收项）；本票最长 10 s 全双工 + 8 s AEC。
- 未测网络/浏览器端到端延迟，只有板端声学回环。
- AEC 的 `GetDelayMetrics` 未收敛，未做自适应延迟。
- 2 period（40 ms）缓冲的 xrun 表现未验证。
