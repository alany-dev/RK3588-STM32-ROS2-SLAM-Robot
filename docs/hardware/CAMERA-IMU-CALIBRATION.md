# LubanCat-5 IMX415 cam0 + MPU6050 标定操作手册

本手册面向第一次标定的操作者：按顺序执行即可。所有命令在板端执行（SSH 登录 `cat@192.168.0.10`），工作区为 `/home/cat/work/robot-camera`。

## 0. 前置检查

1. 确认相机/IMU 设备与驱动已就绪（DTB 已合并 `i2c3-m0` + `cam0 imx415` + `mpu6050`，见 `docs/workflow/evidence/2026-12-17/lubancat-camera-imu-bringup.md`）：

```bash
ls /dev/video11 /dev/gyrosensor /dev/mma8452_daemon
lsmod | grep -E 'mpu6500|sensor_dev'
grep -E 'gsensor|gyro' /proc/bus/input/devices
```

   `video11` 必须是 `rkisp_mainpath`；若 `eis-live` 旧服务占用了相机，先停掉（已 disable）：`sudo systemctl stop eis-live`。
   若 `mpu6500_*` 未加载：`sudo modprobe sensor_dev mpu6500_acc mpu6500_gyro`（`/etc/modules-load.d/robot-camera-imu.conf` 已配置开机加载）。

2. 构建并加载工作区：

```bash
source /opt/ros/jazzy/setup.bash
cd /home/cat/work/robot-camera
colcon build --packages-select robot_camera
source install/setup.bash
```

3. 建议在相机视野正前方放一块刚性平面（墙/桌面），标定时不要移动相机后面的镜头或拆装 IMU，否则外参会失效。

## 1. 打印标定板

```bash
ros2 run robot_camera make_checkerboard.py --output /tmp/checkerboard_9x6_25mm.png
```

- 生成 10×7 方格（内角点 9×6）、25 mm/格、300 dpi 的 PNG。
- **按 100% 实际大小打印，不要"适合页面"缩放**；打印后用尺子量一个方格的实际边长，后面用 `--square <米>` 传入实测值（例如 24.8 mm → `--square 0.0248`）。
- 贴在平整硬板上（不要贴在有褶皱的纸上），保证黑白对比清晰、不反光。

## 2. 启动相机 + IMU 节点

标定期间先关闭开机自动零偏，避免把原始数据当成已校准：

```bash
source /opt/ros/jazzy/setup.bash
source /home/cat/work/robot-camera/install/setup.bash
ros2 run robot_camera mpu6050_node --ros-args -r __node:=mpu6050 \
  -p calibrate_on_start:=false -p calibration_file:="" &
ros2 run robot_camera camera_node --ros-args -r __node:=camera \
  -p max_fps:=30 -p camera_info_url:="" &
```

（也可以 `ros2 launch robot_camera camera_imu.launch.py calibrate_on_start:=false calibration_file:="" camera_info_url:=""`，但下面按两个终端分别运行更便于替换参数。）

快速自检：`ros2 topic hz /image_raw` 应约 30 Hz，`ros2 topic hz /imu` 应约 100 Hz。

## 3. 相机内参标定

保持节点运行，另开终端：

```bash
source /opt/ros/jazzy/setup.bash
source /home/cat/work/robot-camera/install/setup.bash
mkdir -p ~/robot-calibration
ros2 run robot_camera calibrate_camera.py --pattern 9x6 --square 0.025 \
  --views 25 --output ~/robot-calibration/camera_info.yaml
```

操作要点：
- 把标定板放在镜头前约 0.3–1.0 m，**缓慢**移动/倾斜（约 30°–45°），覆盖画面的四角和中心；不要只在中间平移。
- 每个视角停留约 0.5 s，工具会自动抓取 25 个清晰视角（存到 `~/robot-calibration/camera_views/view_XX.png`）。
- 看到 `RMS reprojection error` 小于 1.0 px 视为合格；若偏大，删掉模糊/反光/未完整入画的视角后重跑，或重录。
- 输出 YAML 可直接被 `camera_node` 的 `camera_info_url:=file:///home/cat/robot-calibration/camera_info.yaml` 加载。

离线重算（已保存的视角）：

```bash
ros2 run robot_camera calibrate_camera.py --from-images ~/robot-calibration/camera_views \
  --pattern 9x6 --square 0.025 --output ~/robot-calibration/camera_info.yaml
```

## 4. IMU 零偏与六面标定

### 4.1 静态零偏（必须，静止 30 s）

```bash
ros2 run robot_camera calibrate_imu.py --mode static --seconds 30 \
  --output ~/robot-calibration/imu_calibration.yaml
```

- 期间把模块**静止**放在桌面，不要碰线。
- 输出 `gyro_bias_dps`、`gyro_noise_dps`、`accel_mean_mps2`、`accel_norm_mean_mps2`。静止时加速度模长应接近 9.81（±0.3 内）；明显偏离说明安装或量程/标定异常。

### 4.2 六面标定（可选，但推荐；修正加速度零偏与比例）

```bash
ros2 run robot_camera calibrate_imu.py --mode sixpos --seconds 2.5 \
  --output ~/robot-calibration/imu_calibration.yaml
```

工具会依次提示：`X 轴读数 +9.8 → -9.8`、`Y 轴 +9.8 → -9.8`、`Z 轴 +9.8 → -9.8`（单位 m/s²）。按提示把模块翻转，使对应轴朝上/朝下并保持稳定，看到 `recorded ...` 后继续下一个方向。6 个方向完成后写入 `accel_scale`、`accel_bias_mps2`、`gyro_bias_dps`（保留已有的 `axis_rotation`）。

应用标定：启动 IMU 节点时带：

```bash
ros2 run robot_camera mpu6050_node --ros-args -r __node:=mpu6050 \
  -p calibrate_on_start:=false \
  -p calibration_file:=/home/cat/robot-calibration/imu_calibration.yaml
```

> 注意：`calibrate_imu.py` 读取的是 `/imu` 当前输出。如果节点开着 `calibrate_on_start:=true`，输出已经扣过零偏，标定得到的只是残差。**必须先以 `calibrate_on_start:=false` 且空 `calibration_file` 运行节点再标定**。

## 5. 相机–IMU 外参与时间偏移标定

需要标定板 + 相机 + IMU 一起运动，同时把相机画面和 `/imu` 录成 bag。

1. 用上面已加载 `calibration_file` 的 IMU 节点 + 相机节点（`axis_rotation` 保持单位阵，即 `mpu6050_node` 输出芯片原始轴向；`camera_info_url` 用第 3 步结果）。
2. 录包（另开终端）：

```bash
source /opt/ros/jazzy/setup.bash
source /home/cat/work/robot-camera/install/setup.bash
ros2 bag record /image_raw /imu -o ~/robot-calibration/cam_imu_bag
```

3. 手持整个相机-IMU 模组，让标定板始终完整出现在画面里，绕三个轴**平滑**来回转动约 15–30 秒（角速度约 0.5–1.5 rad/s，不要猛甩，避免运动模糊）。然后 Ctrl-C 停止录制。
4. 计算：

```bash
ros2 run robot_camera calibrate_camera_imu.py \
  --bag ~/robot-calibration/cam_imu_bag \
  --camera-info ~/robot-calibration/camera_info.yaml \
  --pattern 9x6 \
  --output ~/robot-calibration/camera_imu.yaml
```

输出：
- `time_offset_sec`：`gyro(t_cam + offset)` 与相机帧 `t_cam` 对齐；填到 `camera_node` 的 `sync_time_offset_sec`。
- `axis_rotation`：行优先 3×3 旋转矩阵，把当前 `/imu` 向量映射到 `camera_imu_link`（已按 URDF 中 `mix415_optical_joint` 的 rpy `-pi/2 0 -pi/2` 换算）；填到 `mpu6050_node` 的 `axis_rotation`。
- `R_optical_imu`、`residual_rms_rad_s`、`pairs`：诊断用。`residual_rms_rad_s` 应明显小于 `mean_angular_speed_rad_s`（例如 < 0.2 rad/s）；`pairs` 至少 15。

## 6. 应用并验证

把参数写进启动命令（或 `config/camera_imu.yaml` 中的 `camera_info_url`、`calibration_file`、`axis_rotation`、`sync_time_offset_sec`）：

```bash
ros2 launch robot_camera camera_imu.launch.py \
  camera_info_url:=file:///home/cat/robot-calibration/camera_info.yaml \
  calibration_file:=/home/cat/robot-calibration/imu_calibration.yaml \
  calibrate_on_start:=false \
  sync_time_offset_sec:=<第5步 time_offset_sec> \
  # axis_rotation 需写入 config 或单独传参（见下）
```

`axis_rotation` 是列表参数，直接写入 `config/camera_imu.yaml` 的 `mpu6050.ros__parameters.axis_rotation`（9 个数，行优先）最方便。

验证：
1. 日志出现 `camera started ... calibrated=true`、`loaded calibration`、`gyro_bias_source=calibration_file`。
2. `ros2 topic echo /camera_info --once` 的 K/d 与 `camera_info.yaml` 一致。
3. `ros2 topic hz /camera/imu_sync` 应与 `/image_raw` 同频（30 Hz），且 `ros2 topic echo /camera/imu_sync --once` 的 header.stamp 与对应图像帧相同。
4. 轴向自检：把模组绕相机光轴（optical z，镜头指向）左右转动，`/imu` 的 `angular_velocity.z` 应为主响应；绕相机 x（右）转，`x` 应为主响应。方向反了说明 axis_rotation 符号/顺序有误，重跑第 5 步。
5. 若重跑第 5 步：已应用正确 `axis_rotation` 后，工具应输出近似单位阵（残差旋转），`R_optical_imu` 应接近 URDF 的 optical←link 旋转——这可以反过来验证外参。

## 7. 时间同步与精度说明

- 相机时间戳来自 V4L2 缓冲区内核时间戳（`CLOCK_MONOTONIC`，SOF/曝光起始时刻），节点转换为系统时间后发布；与 DQ 时刻相差约 17 ms（固定偏移，已包含在时间戳语义里，不要另行补偿）。
- IMU 时间戳来自 evdev 事件时间戳（内核时钟）。`/camera/imu_sync` 在每帧相机时间戳处对 `/imu` 线性插值，发布与图像帧同 stamp 的 IMU 样本。
- 当前是**软件时间戳对齐**，不是硬件触发同步（没有找到 IMX415/MPU6050 之间的硬件同步信号线）；实测帧间隔抖动约 ±1.5 ms，时间偏移标定分辨率 0.5 ms。微秒级硬件同步需要外部触发/时间戳输入，本硬件未接线，不做承诺。

## 8. 常见问题

| 现象 | 原因/处理 |
|---|---|
| `VIDIOC_S_FMT NV12 failed` / 设备忙 | 旧 `eis-live` 或其它进程占用 `/dev/video11`；`sudo systemctl stop eis-live` 后重试 |
| `DMA_HEAP_IOCTL_ALLOC failed` | `/dev/dma_heap/cma` 不存在或被占满；检查 `ls /dev/dma_heap`、`dmesg` |
| `RGA convert failed` | 检查分辨率/stride 与 RGA 支持；`dmesg` 查看 rga 报错 |
| IMU 话题无数据 | `lsmod` 是否加载 `mpu6500_acc/mpu6500_gyro`；`/dev/input/event5,6` 是否可读（video 组）；`calibrate_on_start` 默认需要 100 个样本静止标定，启动后等约 1 s |
| `calibrate_camera.py` 抓不到视角 | 光照不足/反光/标定板未完整入画/`--square` 或 `--pattern` 不对 |
| `calibrate_camera_imu.py` 报 `only N checkerboard poses` | 录包时标定板没有一直完整可见，或转动过快模糊；重录 |
| 外参旋转残差大 | 确认 `/imu` 已加载 bias 标定且 `axis_rotation` 为单位阵（首次）；确认相机帧和 IMU 帧来自同一时刻/同一模组 |

## 9. 硬件/驱动层可继续优化的空间（已评估，未实施）

- **采集链路**：已用 V4L2 multi-planar DMABUF（`/dev/dma_heap/cma`）+ RGA 硬件 NV12→RGB888，V4L2 到 RGA 零拷贝；ROS `sensor_msgs/Image` 发布仍需一次 CPU 拷贝（消息内存归 ROS 所有）。rkisp mainpath 的 `VIDIOC_EXPBUF` 不支持（返回 EINVAL），但 DMABUF import 正常，不影响当前链路。
- **ISP/3A**：`rkaiq_3A_server` 使用 IQ 文件 `imx415_CMK-OT2022-PX1_IR0147-50IRC-8M-F20-1080p.json`；V4L2 mainpath 只暴露 Image Processing Controls，手动曝光/增益/3A 模式切换需走 rkaiq/ISP 参数 ioctl，目前未改，保持自动 3A。传感器模式由 DTB overlay 决定（当前 1080p60，实测 ISP 出帧 60 fps）；`max_fps` 可在节点侧限 30/60。
- **IMU 驱动**：Rockchip `sensor-dev` 在 probe 末尾把 `poll_delay_ms` 固定为 30 ms，且 `sensor_reset_rate(rate)` 实际延迟为 `rate-4`；实测 `rate=14`(10 ms) 时 accel≈73 Hz、gyro≈13 Hz，`rate=8`(4 ms) 时两者≈100 Hz。节点已用 `poll_delay_ms=4` 获得稳定 100 Hz。若需更高/更稳采样，需要重构该内核驱动（当前未改内核）。
- **同步**：软件时间戳 + 离线偏移标定；硬件微秒级同步需额外触发线/硬件时间戳支持，当前硬件未提供。
