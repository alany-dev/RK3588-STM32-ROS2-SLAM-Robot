# 媒体采集、EIS/GPU 与 IMU 基准（票 02）

本目录对应实施票 02（媒体采集、EIS/GPU 与 IMU 基准），在 RK3588 LubanCat-5 上实测 V4L2/ISP DMA-BUF 采集、Mali-G610 GPU 陀螺 3-DOF EIS warp 链路、相机背部 IMU 访问与采样率，并记录 EIS 标定项与启用/旁路条件。

## 结论摘要（2026-12-21，板端主机 `lubancat`，Linux 6.1.172，Ubuntu 24.04.5）

- **V4L2/ISP DMA-BUF 采集通过**：`/dev/video11`（`rkisp_mainpath`，rkisp_v6）输出 1920x1080 NV12，`V4L2_MEMORY_DMABUF` + `/dev/dma_heap/cma` 4 buffer，stride 1920、driver sizeimage 3,110,400 B，按 `ALIGN(height,16)=1088` 分配 3,133,440 B。
  - 1080p30（消费端按 30 fps 限速，设备按 DTB 1080p60 出帧）：EIS 旁路 29.95 fps，EIS 启用 29.94 fps，`dq_errs=0`、`timeouts=2`（启动段），帧间隔 p50 33.334 ms / p95 33.376 ms，DQ 延迟 p50 16.40 ms。
  - 1080p60：旁路 59.69 fps，EIS 启用 59.67 fps，0 丢帧，帧间隔 p50 16.667 ms / p95 16.709 ms。
- **GPU EIS warp 可行且远低于预算**：`/dev/dri/renderD128`（panthor）上 EGL 1.5/GLES 3.1（Mesa 26.2.3，Mali-G610 MC4 Panfrost）；R8（Y）、GR88（UV）dma-buf 可作为纹理导入，ABGR8888 dma-buf 可作为 FBO 渲染目标。
  - 1080p 输入 1536x864 输出（80% 裁剪）最重场景（crop80 + roll 1° + RS 斜率 0.01 + k1=-0.1）：GPU 单帧 p50 0.496 ms / p95 0.549 ms（`gpu_1080p.json`），远低于 33 ms；1080p60 预算 16.7 ms 同样满足。
  - 实际 1080p30 采集+EIS（含 GL 交换/同步）：GPU 单帧 p50 1.911 ms / p95 2.328 ms；1080p60 采集+EIS：p50 1.896 ms / p95 2.049 ms。
  - 80% 裁剪 + 上述 3-DOF/RS/畸变 warp 的输出全不透明像素占比 0.0%（无黑边；`glReadPixels` 检查）。
  - 注意：dma-buf 作为 GL 渲染目标后，CPU/mmap 读回必须做 `DMA_BUF_IOCTL_SYNC`（仅 `glFinish` 会得到不完整 tile；已写入基准源码）。
  - `EGL_EXT_image_dma_buf_import` 可用；NV12 单平面 fourcc 与 RG88 被拒绝（`EGL_BAD_MATCH`），必须拆成 R8 + GR88 两个 EGLImage。
- **IMU 直读 I2C 达到 ≥200 Hz**：解除内核 `mpu6500_gyro` / `gsensor_mpu6500` 绑定并黑名单后，`/dev/i2c-3` 0x68 直读 14 字节 burst，1 kHz 配置（SMPLRT_DIV=0）下实测 **588.3 Hz**（30 s，17,650 样本，errors 0，dt p50 1.686 ms / p95 1.744 ms）。
  - 寄存器回读确认：WHO_AM_I=0x68，PWR_MGMT_1=0x01，DLPF_CFG=3（gyro 42 Hz / accel 44 Hz，4.9 ms），GYRO_CONFIG=0x08（±500 dps，65.5 LSB/dps），ACCEL_CONFIG=0x00（±2 g，16384 LSB/g），SMPLRT_DIV=0。
  - 静态 30 s 实测（DLPF 42 Hz，±500 dps）：gyro 均值 (-6.4254, -4.7128, -0.2398) dps（零偏，LSB 均值 -420.86, -308.69, -15.70），噪声 sd (0.0402, 0.0518, 0.0506) dps；accel 均值 (-0.9216, 0.0118, 0.1298) g，norm 0.9308 g；温度 16.21 °C。
  - 旧内核 evdev 路径实测仅 128.58 Hz（gyro）/ 128.69 Hz（accel），已作为历史对照保留；当前该路径及 `/dev/gyrosensor`、`/dev/mma8452_daemon`、`/dev/input/event5/6` 已由系统准备脚本解除并禁用。旧相机/IMU 包已退役；运行时由 `robot_webrtc_av` 直读 `/dev/i2c-3`。
- **EIS 标定与启用条件**：`K_stab`、相机内参/畸变、`R_optical_imu`、`time_offset` 尚未在板端实机标定（`/home/cat/robot-calibration` 为空，缺棋盘格实拍标定）；IMX415 读出时间/方向与曝光时间路径已探测但未打通（见下节）。
  - **当前 EIS 必须旁路**：按票 06 的启用条件，缺任一标定/时序项即旁路并上报 degraded，输出未变形采集帧。运行时 EIS GPU 路径与 IMU ≥200 Hz 已实测可行，标定/时序/曝光仍是未满足的前置缺口。
  - 旧版基线记录见 `tools/webrtc/media/eis_calibration_record.json`（schema_version `robot-webrtc-eis-calibration-v1`）；新的版本化标定由 `robot_calibration` 产出 `calibration.yaml`（schema `robot-calibration-v1`），两者均可被 AV 加载，补齐标定后更新 `calibration_version`。
- **传感器读出/曝光探测（2026-12-21）**：IMX415 当前模式 1944x1096、VTS 2250 行（vblank 1154）、像素率 356.8 MHz、实测 60.023 fps（帧周期 16.664 ms）。按帧周期/VTS 推算行时间约 **7.41 µs**、1080 行读出约 **8.0 ms**（未用频闪/LED 直测，方向按自上而下假设，属推导值，置信度标注在 `media_sensor_timing_probe.json`）。`/dev/v4l-subdev2` 暴露 `V4L2_CID_EXPOSURE`（0x00980911，范围 4..2242，当前 AE 约 1350 行，语义为曝光行数，驱动写 `SHR0=VTS-value`）与 VBlank（1154..31671）、HBlank（6856）、Analogue Gain、Link Frequency、Pixel Rate 等控制；**不在推流时**写曝光生效（500/2200 均可回读），**推流期间** `S_CTRL` 返回 0 但 80 ms 后 `G_CTRL` 仍为 1350（被 rkaiq 3A 的 AE 覆盖）；推流中改 VBlank 会被接受但采集停帧、ISP 报 stream timeout（已恢复 1154）。因此逐帧曝光时间目前不向 EIS 暴露，手动曝光需走 rkaiq/ISP 3A 集成，不能靠 subdev 控制硬改。

## 文件

| 文件 | 说明 |
|---|---|
| `media_eis_bench.cpp` | 板端 C++ 基准：`capture`（V4L2 `/dev/video11` NV12 DMABUF 采集 + GLES EIS warp，支持 `--bypass`、`--scenario`、1080p30/60）、`gpu`（无相机的场景 sweep）、`probe`（设备/权限/驱动探测） |
| `imu_bench.cpp` | 板端 IMU 基准：优先直接 I2C（配置 MPU6050 并读 0x3B 14 字节 burst，统计速率/零偏/静态噪声），兼容旧 evdev 路径；参数 `--seconds --delay-ms --fsr --dlpf --rate-div --i2c-dev --direct-only` |
| `eis_calibration_record.json` | 票 02 的标定与实测基线记录（schema v1）：已测采集/GPU/IMU 数据、缺失的 K_stab/外参/时间偏移/读出/曝光字段、EIS 启用/旁路条件；新标定记录由 `robot_calibration` 产出 `calibration.yaml`（`robot-calibration-v1`） |
| `../results/raw/media_*.json` | 原始 JSON：1080p30/60 旁路与 EIS、GPU 1080p/720p 场景 sweep、IMU 旧 evdev（`media_imu_run.json`）与直读 30 s（`media_imu_direct_30s.json`）、IMX415 读出/曝光探测（`media_sensor_timing_probe.json`） |
| `../../../targets/lubancat-5/cam-imu/` | 板端部署资产：`98-robot-imu-i2c.rules`、`robot-camera-imu-direct.conf`、`robot-imu-direct-prepare`（+ `.service`）、幂等安装脚本 `install_imu_direct.sh` |

## 复现

板端编译（Ubuntu 24.04，已有 EGL/GLES/GBM/libdrm 与内核头）：

```bash
g++ -O2 -std=c++17 -o /tmp/media_eis_bench media_eis_bench.cpp -lEGL -lGLESv2 -lgbm -ldrm -lm
g++ -O2 -std=c++17 -o /tmp/imu_bench imu_bench.cpp -lm
```

采集基准（不占用 3A/IMU；运行前确认 `rkaiq_3A.service` 与旧 `eis-live` 不抢 `/dev/video11`）：

```bash
# 1080p30 旁路（消费者按 30 fps 限速）
/tmp/media_eis_bench --mode capture --width 1920 --height 1080 --fps 30 --seconds 8 --bypass --json cap_1080p30_bypass.json
# 1080p30 EIS 最重场景（80% 裁剪 + roll 1° + RS + 畸变）
/tmp/media_eis_bench --mode capture --width 1920 --height 1080 --fps 30 --seconds 8 --scenario crop80_all --json cap_1080p30_eis.json
# 1080p60 旁路/EIS
/tmp/media_eis_bench --mode capture --width 1920 --height 1080 --fps 60 --seconds 6 --bypass --json cap_1080p60_bypass.json
/tmp/media_eis_bench --mode capture --width 1920 --height 1080 --fps 60 --seconds 6 --scenario crop80_all --json cap_1080p60_eis.json
# 无相机 GPU 场景 sweep
/tmp/media_eis_bench --mode gpu --width 1920 --height 1080 --frames 300 --json gpu_1080p.json
/tmp/media_eis_bench --mode gpu --width 1280 --height 720 --frames 300 --json gpu_720p.json
```

IMU 直读 I2C（需先安装 `targets/lubancat-5/cam-imu/install_imu_direct.sh`，脚本会安装 udev 规则、解除/黑名单旧驱动并启用准备服务）：

```bash
sudo targets/lubancat-5/cam-imu/install_imu_direct.sh
/tmp/imu_bench --seconds 30 --direct-only > media_imu_direct_30s.json
```

## 实测数据摘要

### 采集（`/dev/video11`，1920x1080 NV12，DMABUF/cma，4 buffers，stride 1920，aligned_h 1088，buffer_bytes 3,133,440）

| 配置 | 设备 fps | 交付 fps | 限速丢弃 | dq_errs | dt p50/p95 ms | DQ-ts p50 ms | GPU p50/p95 ms |
|---|---|---|---|---|---|---|---|
| 1080p30 旁路 | 59.77 | 29.95 | 239 | 0 | 33.334 / 33.376 | 16.40 | - |
| 1080p30 EIS | 59.75 | 29.94 | 239 | 0 | 33.334 / 33.376 | 16.40 | 1.911 / 2.328 (max 3.15) |
| 1080p60 旁路 | 59.69 | 59.69 | 0 | 0 | 16.667 / 16.710 | 16.36 | - |
| 1080p60 EIS | 59.67 | 59.67 | 0 | 0 | 16.667 / 16.709 | 16.39 | 1.896 / 2.049 (max 2.89) |

说明：DTB 当前为 1080p60 传感器模式；30 fps 配置由基准按 30 fps 周期限速（每两帧取一帧），非 ISP 降速。所有 EIS 运行输出全不透明像素占比 0.0%。

### GPU 场景 sweep（输入 1920x1080 NV12，输出 1536x864 / 1280x720→1024x576，300 帧，含 `glFinish`）

| 场景 | 1080p p50 / p95 / max ms | 720p p50 / p95 / max ms |
|---|---|---|
| identity | 0.600 / 1.920 / 2.281 | 0.374 / 0.989 / 1.155 |
| crop80 | 0.550 / 0.573 / 0.645 | 0.356 / 0.422 / 0.490 |
| crop80_3dof (roll 1°) | 0.522 / 0.588 / 0.676 | 0.359 / 0.423 / 0.495 |
| crop80_rs (+ rs_k 0.01) | 0.513 / 0.575 / 0.632 | 0.358 / 0.493 / 0.539 |
| crop80_distort (+ k1 -0.1) | 0.504 / 0.564 / 0.671 | 0.363 / 0.466 / 0.519 |
| crop80_all | 0.496 / 0.549 / 0.605 | 0.353 / 0.478 / 0.528 |

GPU devfreq 为 `simple_ondemand`：空闲 200 MHz，600 帧 sweep 期间 60 次采样中 18 次升到 1 GHz（其余 200 MHz）；sweep 后 gpu-thermal 33.3 °C、soc-thermal 32.4 °C（采样于 `media_gpu_*.json` 之外的补充探测，仍在 30–34 °C 范围）。

### IMU（直读 I2C，30 s，静止）

- 设备/驱动：I2C3 `0x68`（MPU6050 兼容），内核绑定 `gyro_mpu6500` / `gsensor_mpu6500` 已通过准备服务解除并黑名单；`/dev/i2c-3` 权限 `root:cat 0660`（`98-robot-imu-i2c.rules`）。
- 配置：SMPLRT_DIV=0（1 kHz ODR），DLPF_CFG=3（gyro 42 Hz / accel 44 Hz，4.9 ms），GYRO_CONFIG=0x08（±500 dps，65.5 LSB/dps），ACCEL_CONFIG=0x00（±2 g，16384 LSB/g），PWR_MGMT_1=0x01（PLL X 陀螺为时钟）。
- 实测：588.30 Hz（17,650 samples / 30 s，errors 0，meets_200hz=true），dt p50 1.6858 ms / p95 1.7435 ms / max 3.5745 ms，全量 1 ms 轮询无重复样本丢失。
- 静态读数：gyro 均值 (-6.4254, -4.7128, -0.2398) dps，sd (0.0402, 0.0518, 0.0506) dps；accel 均值 (-0.9216, 0.0118, 0.1298) g，sd (0.00155, 0.00157, 0.00211) g；温度 16.21 °C。
- 陀螺零偏作为“安装时静止 30 s 均值”记录在 `eis_calibration_record.json`；温度/重装后需重测。量程、DLPF、ODR、零偏均由寄存器回读/实测确认，不再使用假设值。

## EIS 启用/旁路条件与后续缺口

- 硬件/GPU 路径：**可行**（Mali-G610 Panfrost + Mesa GLES 3.1，R8/GR88/ABGR8888 dma-buf 导入与 FBO 渲染可用；1080p30/60 单帧 GPU 远低于 33 ms/16.7 ms）。
- IMU 采样：**已满足**（直读 I2C 588 Hz > 200 Hz；零偏、量程 ±500 dps、DLPF 42 Hz、1 kHz ODR 已记录；无 I2C 争用）。
- 标定前置（当前全部缺失，EIS 旁路）：
  - 相机内参/畸变与 `K_stab`（80% 裁剪 1536x864 + 虚拟旋转），需棋盘格实拍标定并带版本号；
  - `R_optical_imu`、`time_offset_sec`（`ros2 run robot_calibration calibrate_camera_imu.py`，AV 标定模式下录包计算）；
  - IMX415 读出时间/方向（按 1080p30/60 模式分别标定）、曝光时间获取路径（rkaiq/ISP 3A；非特权进程当前不可用）；
- 版本化记录：`robot_calibration` 的 `build_calibration_record.py` 产出 `calibration.yaml`（可从 `eis_calibration_record.json` 基线叠加新标定）；补齐后更新 `calibration_version` 并加载到 AV（见 `docs/hardware/CAMERA-IMU-CALIBRATION.md`）。

## 运行时消费（票 08）

`robot_webrtc_av` 通过参数 `calibration_file` / `eis_calibration_file` 读取 `robot_calibration` 产出的 `calibration.yaml`（`robot-calibration-v1`）或本目录的旧版 `eis_calibration_record.json`（`robot-webrtc-eis-calibration-v1`，YAML/JSON 均可）。启用条件由运行时强校验：`calibration_version`、相机 K/D、`K_stab`、`R_optical_imu`、`time_offset_sec`、`readout_time_ms`、`readout_direction`、逐帧曝光路径可用性（记录中的 `exposure_time_path` 不可为 unavailable，或显式 `exposure_time_available` 为 true）与陀螺零偏都必须有效；任一缺失即旁路并上报 `calibration_incomplete`，这是票 02 定义的启用条件。当前文件所有几何/时序字段为 null 且曝光路径标记 unavailable，因此板上按设计保持旁路。时间对齐约定为 `camera_time = gyro_timestamp - time_offset_sec`（样本与 V4L2 SOF 同用 CLOCK_MONOTONIC）；运行时把所用的原始样本时间与偏移写入 `FrameMeta.eis`。注意：本次实现只按该记录做启用门校验，尚未接入逐帧曝光时间读取（rkaiq/ISP 3A 集成仍属票 23 范围）；因此即使补齐几何标定，也只有在曝光路径真实可用并接入后才能宣称板端 EIS 启用完成。

## 注意与限制

- 本次直读 I2C 方案已修改板端系统状态：安装 udev 规则、黑名单并卸载 `mpu6500_gyro`/`mpu6500_acc`/`sensor_dev`、启用 `robot-imu-direct-prepare.service`。部署文件与幂等脚本在 `targets/lubancat-5/cam-imu/`；回滚需删除这些文件、恢复被改名的 `robot-camera-imu.conf` 后重启。
- 旧相机/IMU 包依赖 `/dev/gyrosensor`、`/dev/mma8452_daemon` 与 evdev，已随退场删除；当前板上这些设备已不存在，运行时与标定模式统一走 `robot_webrtc_av` 直读 `/dev/i2c-3`。
- GPU 输出 dma-buf 供 MPP/CPU 使用前必须做 DMA-BUF sync（源码已调用）；仅 `glFinish` 会有部分 tile 未写回。
- 1080p60 当前由传感器模式决定；本票测得的 GPU 时间支持 60 fps，但标定/时序缺失时仍保持 EIS 旁路。
- 传感器读出/曝光探测的探针源码在板端 `/tmp/media_bench/`（`subdev_ctrls.cpp`、`exposure_probe.cpp`、`exp_try.cpp`、`exposure_stream.cpp`、`vblank_test.cpp`），未入库；结果已固化在 `tools/webrtc/results/raw/media_sensor_timing_probe.json`。