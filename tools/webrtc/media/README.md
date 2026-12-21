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
- **IMU 当前只能走内核 evdev 路径，约 128 Hz，未达 ≥200 Hz**：`mpu6500_gyro` + `gsensor_mpu6500` 绑定在 I2C3 0x68/0x68-1；`/dev/input/event6`（gyro）与 `/dev/input/event5`（accel）可用（`video` 组），实测 gyro 128.58 Hz、accel 128.69 Hz（5 s 644 样本；dt p50 6.725 ms / p95 10.852 ms）。
  - 直读 `/dev/i2c-3` 失败：`root:i2c 0660`，`cat` 不在 `i2c` 组，且两路 I2C client 已被内核驱动占用；需 udev/组权限并解除驱动绑定才能直接访问，且当前无 sudo。
  - 驱动资源：DT `poll_delay_ms=10`（evdev 实测约 128 Hz，非严格 10 ms）；寄存器配置（量程、DLPF、SMPLRT_DIV）未能通过内核驱动读出，`gyro_mpu6500` 驱动只配置 `PWR_MGMT_1 (0x6B)`，不设置量程/DLPF；misc `GET_DATA (0x800C4D04)` 不可用（errno）。因此陀螺量程/DLPF 没有板端可回填的实测值，需在权限/驱动方案落地后补齐。
  - 未校准静态读数（仅作服务可用性探针，不可用于 EIS）：gyro raw mean x=-840.47 / y=-626.07 / z=-28.29 LSB（131 LSB/dps 约 -6.42/-4.78/-0.22 dps，含静态零偏），采集期间 accel 同速率。
- **EIS 标定与启用条件**：`K_stab`、相机内参/畸变、`R_optical_imu`、`time_offset`、IMX415 读出时间/方向、曝光时间路径均尚未在板端实机标定/打通（`/home/cat/robot-calibration` 为空；rkaiq 3A 由 root 服务独占，非特权进程不能取得 AE 上下文；`/dev/v4l-subdev2` 的 `V4L2_CID_EXPOSURE` 显示行数范围但受 3A 自动增益控制，且无“读出时间”暴露）。
  - **当前 EIS 必须旁路**：按票 06 的启用条件，缺任一标定/时序项即旁路并上报 degraded，输出未变形采集帧。运行时 EIS GPU 路径可行（本票实测），但标定/时序/IMU ≥200 Hz 是本票未满足的前置缺口。
  - 版本化记录见 `tools/webrtc/media/eis_calibration_record.json`（schema_version `robot-webrtc-eis-calibration-v1`），明确缺失字段与旁路条件；补齐标定后用 `calibration_version` 更新绑定。

## 文件

| 文件 | 说明 |
|---|---|
| `media_eis_bench.cpp` | 板端 C++ 基准：`capture`（V4L2 `/dev/video11` NV12 DMABUF 采集 + GLES EIS warp，支持 `--bypass`、`--scenario`、1080p30/60）、`gpu`（无相机的场景 sweep）、`probe`（设备/权限/驱动探测） |
| `imu_bench.cpp` | 板端 IMU 探针：evdev 采样率与静态均值（gyro EV_REL 3/4/5、accel EV_ABS 0/1/2）、misc ioctl、/dev/i2c-3 权限与驱动占用、可选直读 I2C |
| `eis_calibration_record.json` | 标定与实测版本化记录（schema v1）：已测采集/GPU/IMU 数据、缺失的 K_stab/外参/时间偏移/读出/曝光字段、EIS 启用/旁路条件 |
| `../results/raw/media_*.json` | 原始 JSON：1080p30/60 旁路与 EIS、GPU 1080p/720p 场景 sweep、IMU 运行结果 |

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

IMU 探针（输出 JSON 到 stdout）：

```bash
/tmp/imu_bench --seconds 5 > imu_run.json
```

## 实测数据摘要

### 采集（`/dev/video11`，1920x1080 NV12，DMABUF/cma，4 buffers，stride 1920，aligned_h 1088，buffer_bytes 3,133,440）

| 配置 | 设备 fps | 交付 fps | 限速丢弃 | dq_errs | dt p50/p95 ms | DQ-ts p50 ms | GPU p50/p95 ms |
|---|---|---|---|---|---|---|---|
| 1080p30 旁路 | 59.77 | 29.95 | 239 | 0 | 33.334 / 33.344 | 16.37 | - |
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

GPU 频率实测空闲 200 MHz / 负载后 1 GHz；温度在 sweep/capture 期间 30–34 °C（gpu-thermal 约 33.3 °C，soc-thermal 约 34.2 °C）。

### IMU

- evdev：gyro `/dev/input/event6` 128.58 Hz，accel `/dev/input/event5` 128.69 Hz；dt p50 6.725 ms / p95 10.852 ms（5 s，644 样本）。未达 ≥200 Hz。
- 直接 I2C：`open(/dev/i2c-3, O_RDWR)` 失败 `EACCES`（errno 13）；`/sys/bus/i2c/devices/3-0068/driver` 为 `gyro_mpu6500`，`3-0068-1` 为 `gsensor_mpu6500`。
- 内核驱动：`mpu6500_gyro` 仅写 `PWR_MGMT_1`；未设置 `GYRO_CONFIG`/`CONFIG`/`SMPLRT_DIV`，无法从用户态回读量程/DLPF/ODR。`sensor_dev` 的 `gyro_dev_ioctl` 支持 ENABLE (0x40044D02)、SET_DELAY (0x40044D00)、GET_DATA (0x800C4D04，实测不可用)；`gsensor` 的 `SET_RATE (0x40026110)` 设置的是加速度计侧且实测不改变 gyro 输出率（测试 10–100 ms 均约 164 Hz）；`SET_DELAY(0)` 与 `SET_DELAY(500)` 未使 gyro 超过约 130–165 Hz。**≥200 Hz 需直接 I2C/驱动改造或 udev+解除内核驱动占用。**
- 未校准零偏/静态读数（131 LSB/dps、16384 LSB/g 假设）：gyro mean (-840.47, -626.07, -28.29) LSB ≈ (-6.42, -4.78, -0.22) dps，含零偏，不能直接用于 EIS；accel mean (-15086.9, 198.99, 2125.04) LSB。

## EIS 启用/旁路条件与后续缺口

- 硬件/GPU 路径：**可行**（Mali-G610 Panfrost + Mesa GLES 3.1，R8/GR88/ABGR8888 dma-buf 导入与 FBO 渲染可用；1080p30/60 单帧 GPU 远低于 33 ms/16.7 ms）。
- 标定前置（当前全部缺失，EIS 旁路）：
  - 相机内参/畸变与 `K_stab`（80% 裁剪 1536x864 + 虚拟旋转），需棋盘格实拍标定并带版本号；
  - `R_optical_imu`、`time_offset_sec`（`calibrate_camera_imu.py`，现有工具但未实机跑）；
  - IMX415 读出时间/方向（按 1080p30/60 模式分别标定）、曝光时间获取路径（rkaiq/ISP 3A；非特权进程当前不可用）；
  - IMU 量程/DLPF 配置与陀螺零偏标定；
  - IMU ≥200 Hz 稳定采样（当前内核 evdev 约 128 Hz；直读 I2C 被权限与驱动占用阻塞）。
- 版本化记录：`eis_calibration_record.json`（缺失字段为 null，`eis_enabled=false`），补齐后更新 `calibration_version` 与字段并回填票 08。

## 注意与限制

- 本票未修改设备树、服务、内核驱动或系统 sudoers；`/dev/i2c-3` 权限与 IMU 驱动占用需在部署/后续票（权限 udev、驱动适配）中处理。
- GPU 输出 dma-buf 供 MPP/CPU 使用前必须做 DMA-BUF sync（源码已调用）；仅 `glFinish` 会有部分 tile 未写回。
- 1080p60 当前由传感器模式决定；本票测得的 GPU 时间支持 60 fps，但标定/时序缺失时仍保持 EIS 旁路。
