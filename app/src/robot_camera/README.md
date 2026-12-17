# robot_camera

LubanCat-5 IMX415 cam0 and camera-back MPU6050 ROS 2 data chain (C++ nodes).

完整标定步骤见 [`docs/hardware/CAMERA-IMU-CALIBRATION.md`](../../../docs/hardware/CAMERA-IMU-CALIBRATION.md)。

## 架构（2026-12-17）

- `camera_node`（C++）：V4L2 multi-planar 采集 `/dev/video11`（`rkisp_mainpath`），通过 `/dev/dma_heap/cma` 分配 DMABUF 直接导入 V4L2（`V4L2_MEMORY_DMABUF`，零拷贝），再用 RGA（`imcvtcolor`，NV12→RGB888）硬件转换后发布 `sensor_msgs/Image`（`/image_raw`，rgb8）与 `CameraInfo`（`/camera_info`，支持 `camera_info_url`）。帧时间戳使用内核 V4L2 缓冲区时间戳（`CLOCK_MONOTONIC`，曝光/SOF 时刻）并转换为系统时间。
- `mpu6050_node`（C++）：通过 Rockchip sensor framework（`mpu6500_acc` / `mpu6500_gyro` 绑定在 I2C3 0x68）启用 `/dev/mma8452_daemon`、`/dev/gyrosensor`，读取 evdev `gsensor`/`gyro` 事件，发布 `sensor_msgs/Imu`（`/imu`，空载约 100 Hz，与相机同跑约 90–96 Hz）。支持 YAML 标定文件（`gyro_bias_dps`、`accel_bias_mps2`、`accel_scale`、`axis_rotation`）与启动时静止零偏。
- 帧同步：`camera_node` 订阅 `/imu`，在每帧相机时间戳（加 `sync_time_offset_sec`）处线性插值，发布与图像帧同 stamp 的 `/camera/imu_sync`（`sensor_msgs/Imu`，frame 沿用 `camera_imu_link`）。这是软件时间戳对齐，不是硬件触发同步。

## 构建与运行

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot_camera
source install/setup.bash
ros2 launch robot_camera camera_imu.launch.py
```

关键参数（`config/camera_imu.yaml`）：

| 参数 | 默认 | 说明 |
|---|---|---|
| `camera.max_fps` | 30 | 0 = 发布所有 ISP 帧（实测 60 fps）；30/60 可选 |
| `camera.camera_info_url` | `""` | 标定后填 `file:///home/cat/robot-calibration/camera_info.yaml` |
| `camera.sync_time_offset_sec` | 0.0 | 来自 `calibrate_camera_imu.py` 的 `time_offset_sec` |
| `mpu6050.poll_delay_ms` | 4 | 4 ms 时 accel/gyro 空载约 100 Hz（10 ms 时驱动实测 73/13 Hz） |
| `mpu6050.calibration_file` | `""` | 标定后填 `/home/cat/robot-calibration/imu_calibration.yaml` |
| `mpu6050.axis_rotation` | 单位阵 | 来自 `calibrate_camera_imu.py` 的 `axis_rotation`（芯片→`camera_imu_link`） |

## 标定工具（`ros2 run robot_camera ...`）

| 工具 | 用途 |
|---|---|
| `make_checkerboard.py` | 生成 9×6 内角点、25 mm 方格的可打印标定板 |
| `calibrate_camera.py` | 相机内参（实时抓取视角或 `--from-images` 离线重算；`--self-test` 合成验证） |
| `calibrate_imu.py` | IMU 静态零偏（`--mode static`）与六面加速度标定（`--mode sixpos`） |
| `calibrate_camera_imu.py` | 从 rosbag2 计算相机–IMU 旋转 `axis_rotation` 与 `time_offset_sec`（`--self-test` 合成验证） |

实测（2026-12-17，板端）：`camera_node` 1280×720 30 fps 发布时单核约 13%，60 fps 约 21%；`mpu6050_node` 约 2%。合成数据自检：相机内参焦距误差 0.53%；IMU 静态噪声约 0.1 dps；相机-IMU 时间偏移 11.0 ms vs 真值 11.5 ms、旋转误差 0.53°（30 fps 姿态差分 + 100 Hz 陀螺插值）。

## 硬件/内核事实

- 相机：IMX415 on I2C1 0x1a，DTB 合并 `rk3588-lubancat-5-cam0-imx415-1920x1080-60fps-overlay.dtbo`（模式由 DTB 决定；1080p60 实测 ISP 出帧 60 fps）。`rkaiq_3A_server` 使用 `/etc/iqfiles/imx415_CMK-OT2022-PX1_IR0147-50IRC-8M-F20-1080p.json`。
- IMU：MPU6050 on I2C3 0x68（m0 pinmux），Rockchip `mpu6500_acc/mpu6500_gyro` 不检查 WHO_AM_I；模块无 modalias 自动加载，需要 `/etc/modules-load.d/robot-camera-imu.conf`；`/etc/udev/rules.d/99-robot-camera-imu.rules` 给 misc 设备与 `gsensor`/`gyro` evdev 节点 root:video 0660。
- 旧 `eis-live.service` 曾占用 `/dev/video11`，已 stop + disable（可 `systemctl enable --now eis-live` 恢复）。
- `rkisp_mainpath` 不支持 `VIDIOC_EXPBUF`（EINVAL），但 DMABUF import 正常。

## 已知限制

- 相机内参/畸变、相机↔IMU 外参、IMU 轴向映射尚未实机标定（需按手册实操）；`CameraInfo` 未标定时为占位值（`fx=fy=width`）。
- 相机与 IMU 仅软件时间戳同步（内核 V4L2 SOF 时间戳 + evdev 时间戳，时间偏移离线标定）；无硬件触发线，不承诺微秒级硬件同步。
- 离线/实时防抖（EIS）尚未实现；`/camera/imu_sync` 为后续端侧防抖提供对齐的角速度数据。
- 未纳入默认 bringup；Astra 仍为可选路径。
