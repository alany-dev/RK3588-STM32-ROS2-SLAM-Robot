# LubanCat-5 IMX415 cam0 + camera-back MPU6050 bring-up (2026-12-17)

- Board: LubanCat-5 (RK3588), Ubuntu 24.04.5, kernel 6.1.172, ROS 2 Jazzy. Board access via SSH; user authorized DTS changes, driver loading and reboot.
- Repo workspace: `/home/yang/projects/robot/RK3588-STM32-ROS2-SLAM-Robot`; board work dir: `/home/cat/work/robot-can-gateway/artifacts/cam-imu/` and `/home/cat/work/robot-camera/`.

## 1. Device tree (backup + static merge + reboot)

- Previous active DTB (already containing the 2026-12-15 static MCP2515 merge): `/boot/firmware/dtbs/rockchip/rk3588-lubancat-5.dtb`.
- Backup: `/home/cat/work/robot-can-gateway/artifacts/cam-imu/pre-cam-imu-20261217-095054/rk3588-lubancat-5.dtb`.
- Merged DTB = previous DTB + vendor `rk3588-lubancat-i2c3-m0-overlay.dtbo` + vendor `rk3588-lubancat-5-cam0-imx415-1920x1080-60fps-overlay.dtbo` + project `mpu6050-i2c3-overlay.dtbo` (overlay source: `mpu6050-i2c3-overlay.dts`; two I2C clients at 0x68 on i2c3, `compatible = "mpu6500_acc"` / `"mpu6500_gyro"`, `type = SENSOR_TYPE_ACCEL/GYROSCOPE`, `irq_enable=0`, `poll_delay_ms=10`, `layout=1`). Merge verified with `fdtoverlay`/`fdtget` before install; installed via `install_cam_imu_dtb.sh` (cmp-verified), then rebooted.
- Verified in merged DTB before reboot: `i2c1`/`i2c3` okay; `dcphy0-imx415@1a` okay; `csi2-dcphy0`, `mipi0-csi2`, `mipi-dcphy-dummy`, `rkcif@fdce0000`, `rkcif-mipi-lvds`, `rkcif-mipi-lvds-sditf`, `rkcif_mmu`, `rkisp0`, `isp0_mmu`, `rkisp0-vir0` all okay; `/i2c@feab0000/mpu_acc@68` and `mpu_gyro@68` present.

## 2. Camera after reboot

- `imx415 1-001a` probed on i2c1; `/dev/media0`, `/dev/media1`, `/dev/video0..19` created; `video11 = rkisp_mainpath` (capture node), `video12 = rkisp_selfpath`.
- dmesg: `imx415 1-001a: s_stream: 1. 1944x1096, hdr: 0, bpp: 10`, `rkcif-mipi-lvds: stream[0] start streaming`, `rkisp rkisp0-vir0: first params buf queue`; `rkaiq_3A_server` running.
- GStreamer capture from `/dev/video11` works: 10 JPEG frames at 1280×720 (image mean 74.2, range 0–255). The old `eis-live.service` (`/home/cat/eis_rtmp/eis_rtmp`) was stopped and disabled (`systemctl disable eis-live`) to free `/dev/video11` for the ROS chain; it is not restarted (re-enable with `systemctl enable --now eis-live` if the old EIS stream is needed instead).

## 3. MPU6050 after reboot

- I2C3 enabled (m0 pinmux); device 0x68 present; `i2cdetect -y 3` shows `UU` at 0x68 (bound to a driver).
- `mpu6500_acc` and `mpu6500_gyro` modules exist but are not auto-loaded by modalias; loaded with `modprobe mpu6500_gyro mpu6500_acc` (also `sensor_dev`), both probes succeeded:
  - `gyro_mpu6500 3-0068: ... input: gyro ... miscdevice: gyrosensor`, `/dev/input/event5`, `/dev/gyrosensor`
  - `gsensor_mpu6500 3-0068-1: ... input: gsensor ... miscdevice: mma8452_daemon`, `/dev/input/event6`, `/dev/mma8452_daemon`
- Raw data (rest, chip orientation): accel X/Y/Z ≈ (−15065, 417, 1737) LSB ⇒ magnitude ≈ 0.926 g (mostly on chip X); gyro raw ≈ (−853, −611, −35.5) LSB at ±250 dps/131 LSB ⇒ zero-rate offsets ≈ (−6.51, −4.66, −0.27) °/s (uncorrected).
- Enable path: accel `GSENSOR_IOCTL_START` (0x6103) on `/dev/mma8452_daemon`; gyro `L3G4200D_IOCTL_SET_ENABLE` (0x40044D02) on `/dev/gyrosensor`; events are EV_ABS ABS_X/Y/Z (accel) and EV_REL ABS_RX/RY/RZ (gyro). Input event timestamps are CLOCK_REALTIME on this kernel. With `poll_delay_ms=10` both sensors publish at **100 Hz** (measured 100.2 Hz).
- Persistence: `/etc/modules-load.d/robot-camera-imu.conf` (sensor_dev, mpu6500_acc, mpu6500_gyro) and `/etc/udev/rules.d/99-robot-camera-imu.rules` (misc devices + evdev nodes → root:video 0660) installed.

## 4. ROS 2 data chain (`app/src/robot_camera`)

- `camera_node`: GStreamer `v4l2src device=/dev/video11 ! video/x-raw,format=NV12,width,height,framerate ! videoconvert ! RGB ! appsink`; publishes `sensor_msgs/Image` (`rgb8`) on `/image_raw` and `CameraInfo` on `/camera_info` with frame `mix415_optical_frame` (matching the canonical model's camera optical frame name). Measured **~40–41.5 fps** at 1280×720 and 640×480 (the 1080p60 sensor mode/ISP delivers ~40 fps to this path); frame stamp lag ≈ 11.8 ms; intrinsics are placeholders (`fx=fy=width`, `cx/cy=center`) until calibrated.
- `mpu6050_node`: enables the kernel sensor framework devices, reads evdev events, publishes `sensor_msgs/Imu` on `/imu` with frame `camera_imu_link`, `orientation_covariance[0] = -1`, ±250 dps / ±2 g scaling, gyro bias calibrated on start while stationary (observed bias ≈ (−6.5, −4.6, −0.3) °/s), `axis_rotation` identity until the extrinsic is measured. Measured **100.0 Hz**, stamp lag ≈ 4.0 ms.
- `ros2 launch robot_camera camera_imu.launch.py` starts both; `camera_node` built and ran on the board (`colcon build --packages-select robot_camera`, 2.4 s).
- Synchronized recording check (640×480, ROS domain 45): `ros2 bag record /image_raw /camera_info /imu` for 5.29 s → 211 images (≈40 Hz), 211 CameraInfo, 530 Imu (100 Hz), 185.8 MiB MCAP. Camera and IMU stamps are system-time (no `/clock` on the board); no hardware sync signal between camera and IMU is implemented yet.

## 5. Limits / not verified

- Camera intrinsics/distortion and the camera↔IMU extrinsic (rotation/translation) are not calibrated; `CameraInfo` K is a placeholder and `axis_rotation` is identity. The IMU chip X axis is mostly vertical at rest in the current mounting, so a proper axis mapping is required before fusion/stabilization.
- Time synchronization between camera frames and IMU samples is software timestamping only (both system-time stamps; measured lags ≈ 12 ms / 4 ms); no trigger or hardware timestamp validation.
- Offline stabilization (EIS) was **not** evaluated in this round; the existing `/home/cat/eis/` scripts and the stopped `eis-live.service` are prior board work, not evidence for the new chain.
- No real-robot motion was performed; `robot_camera` is not enabled in the default bringup yet.
- The old `eis-live.service` remains stopped/disabled; re-enable it only after deciding which process owns `/dev/video11`.

## 6. C++ 实时链路（2026-12-17 第二轮）

Python demo 节点替换为 C++（`app/src/robot_camera/`，ament_cmake，板端 `colcon build --packages-select robot_camera` 通过）：

- **V4L2 采集**：`rkisp_mainpath` 为 multi-planar 设备；`VIDIOC_S_FMT NV12` 后 `bytesperline=1280`、`sizeimage=1382400`。用 `/dev/dma_heap/cma` 分配 4 个 DMABUF 并通过 `V4L2_MEMORY_DMABUF` 导入 V4L2（`REQBUFS`/`QBUF` 均成功）。`VIDIOC_EXPBUF` 对 rkisp mainpath 返回 EINVAL（不支持导出），但 DMABUF import 正常，不影响零拷贝采集。
- **RGA 硬件转换**：`imcvtcolor(NV12→RGB888)` 成功（实测 `IM_STATUS_SUCCESS`）；RGB888 的 RGA `wstride` 必须是像素数（3840 会报 `RGA_BLIT fail: Invalid argument`，改为 1280 后正常）。V4L2 缓冲不经过 CPU，CPU 只在发布 `sensor_msgs::Image` 时拷贝一次到 ROS 消息内存。
- **帧时间戳**：内核 V4L2 缓冲区时间戳为 `CLOCK_MONOTONIC`（`V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC`），实测相邻帧 16.66 ms（60 fps 传感器模式），时间戳与 DQ 时刻相差约 16–20 ms（SOF/曝光时刻语义）。节点用 `realtime - monotonic` 中位数偏移转换为 ROS 系统时间；未对 SOF→DQ 的固定偏移做二次补偿（它属于时间戳语义）。
- **实测性能**：1280×720 NV12→RGB8，`max_fps:=30` 时 `/image_raw` 30.0 Hz、CPU 约 13%（单核百分比）；`max_fps:=0` 时 60.0 Hz、CPU 约 21%；`mpu6050_node` 约 2%。`camera_info` 在 `camera_info_url` 指向标定 YAML 时正确加载（`calibrated=true`，K/d 与 YAML 一致）。
- **IMU 采样率**：Rockchip `sensor-dev` 在 probe 末尾把 `poll_delay_ms` 固定为 30 ms，`sensor_reset_rate(rate)` 实际延迟为 `rate-4`；实测 `rate=14`(10 ms) 时 accel≈73 Hz、gyro≈13 Hz，`rate=8`(4 ms) 时两者≈100 Hz，`rate=20`(16 ms) 时≈50 Hz。节点改用 `poll_delay_ms=4`，`/imu` 空载实测 95.8–100 Hz，与相机同跑（30/60 fps）时约 90–96 Hz（CPU 竞争）；`calibration_file` 加载后日志 `gyro_bias_source=calibration_file`。
- **帧同步**：`camera_node` 在每帧时间戳（+`sync_time_offset_sec`）处对 `/imu` 线性插值，发布 `/camera/imu_sync`；实测与 `/image_raw` 同频（30 Hz / 60 Hz），240/240 与 150/150 样本 stamp 与图像完全一致；60 fps 稳态 `sync_misses 0`（30 fps 首次 5 s 窗口的 40 次 miss 为启动预热，后续窗口不再增加）。
- **标定工具自检**（板端实际运行）：
  - `make_checkerboard.py`：输出 10×7 方格（9×6 内角点）、25 mm、300 dpi PNG（3540×2655 px）。
  - `calibrate_camera.py --self-test`：合成 18 视角，15 视角成功，RMS 0.113 px，焦距恢复误差 0.53%。
  - `calibrate_imu.py --mode static`（对运行中 `/imu` 6 s）：gyro 噪声约 0.09–0.12 dps，accel 模长 9.085 m/s²（静止，chip X 为主）。
  - `calibrate_camera_imu.py --self-test`：合成运动，时间偏移 12.5 ms vs 真值 12.3 ms，旋转误差 0.0076°；另用 rosbag2 合成包（90 帧 30 fps + 320 个 100 Hz IMU，真值 offset 11.5 ms、真值旋转）端到端验证：offset 11.0 ms、旋转误差 0.53°、残差 0.043 rad/s。
- **标定操作手册**：`docs/hardware/CAMERA-IMU-CALIBRATION.md`（内参、IMU 零偏/六面、相机-IMU 外参+时间偏移、应用与验证、常见问题）。
- **未做/限制**：内参/外参/IMU 轴向映射尚未实机标定（需按手册操作）；软件时间戳同步非硬件触发（无同步信号线）；ISP/3A 模式切换未做（保持 `rkaiq_3A_server` 自动 3A，IQ 为 1080p60 文件）；未改内核驱动；端侧防抖（EIS）未实现。
