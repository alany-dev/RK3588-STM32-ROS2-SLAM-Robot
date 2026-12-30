# LubanCat-5 IMX415 cam0 + MPU6050 标定操作手册

本手册面向第一次标定的操作者：按顺序执行即可。所有命令在板端执行（SSH 登录
`cat@192.168.188.6`），工作区为同步后的 `/home/cat/work/robot-webrtc`（见
[`docs/development/DEVELOPMENT-ENVIRONMENTS.md`](../development/DEVELOPMENT-ENVIRONMENTS.md)）。
相机/IMU 的运行时归属在 `robot_webrtc_av`，标定工具在 `robot_calibration`；旧的
相机/IMU 运行时节点已退役。

## 0. 前置检查

1. 确认设备与驱动状态（DTB 已合并 `i2c3-m0` + `cam0 imx415` + `mpu6050`；直读 I2C 需
   先解除 Rockchip sensor-framework 驱动占用）：

```bash
ls /dev/video11 /dev/i2c-3 /dev/dma_heap/cma
lsmod | grep -E 'mpu6500|sensor_dev' || true
ls /etc/modprobe.d/robot-camera-imu-direct.conf /etc/systemd/system/robot-imu-direct-prepare.service 2>/dev/null
```

   `/dev/video11` 必须是 `rkisp_mainpath`；若旧 `eis-live` 服务占用了相机，先停掉：
   `sudo systemctl stop eis-live`。若尚未配置直读 I2C，使用
   `ros2 run robot_calibration install_imu_direct.sh`（root；或
   `targets/lubancat-5/cam-imu/install_imu_direct.sh`）幂等安装 udev 规则、modprobe 黑名单与
   `robot-imu-direct-prepare` 服务；这些资产也随 `robot_calibration/config/` 与
   `deploy/board/udev/` 提供。

2. 构建工作区（本机修改后先 `bash tools/sync_code_to_board.sh --sync-only`）：

```bash
source /opt/ros/jazzy/setup.bash
cd /home/cat/work/robot-webrtc
colcon build --base-paths src --packages-select robot_webrtc robot_calibration
source install/setup.bash
```

3. **停止运行时 AV**，避免与标定模式争抢相机/IMU。标定模式就是 `robot_webrtc_av` 自己
   的调试模式，进程持有独占设备锁（`/tmp/robot_webrtc_av.lock`）；运行时服务没停时再
   启动标定会明确失败并提示锁被占用，不会两个进程同时打开设备：

```bash
# 系统级部署：
sudo systemctl stop robot_webrtc_av.service
# 用户态/开发工作区：
systemctl --user stop robot_webrtc_av.service 2>/dev/null || true
```

## 1. 打印标定板

```bash
ros2 run robot_calibration make_checkerboard.py --output /tmp/checkerboard_9x6_25mm.png
```

- 生成 10×7 方格（内角点 9×6）、25 mm/格、300 dpi 的 PNG。
- **按 100% 实际大小打印，不要"适合页面"缩放**；打印后用尺子量一个方格的实际边长，
  后面用 `--square <米>` 传入实测值（例如 24.8 mm → `--square 0.0248`）。

## 2. 启动 AV 标定/调试模式

```bash
source /opt/ros/jazzy/setup.bash
source /home/cat/work/robot-webrtc/install/setup.bash
ros2 launch robot_webrtc calibration.launch.py \
  calibration_file:=/home/cat/robot-calibration/calibration.yaml
```

`calibration_mode:=true` 时 AV 节点强制关闭编码/感知/音频/WebRTC/EIS，只做采集与调试输出：

- `/robot_webrtc/av/image_raw`（rgb8，按 `image_publish_fps` 限速，默认 10 fps）；
- `/robot_webrtc/av/camera_info`（同帧头；加载到标定 YAML 时使用其中 K/D）；
- `/robot_webrtc/av/imu_debug`（`sensor_msgs/Imu`，rad/s 与 m/s²；**仅标定模式发布**，
  正常运行时绝不发布）。

快速自检：

```bash
ros2 topic hz /robot_webrtc/av/image_raw
ros2 topic hz /robot_webrtc/av/imu_debug
ros2 topic echo /diagnostics --once | grep -E 'calibration\.(mode|version|complete)'
```

## 3. 相机内参标定

保持标定模式运行，另开终端：

```bash
source /opt/ros/jazzy/setup.bash
source /home/cat/work/robot-webrtc/install/setup.bash
mkdir -p ~/robot-calibration
ros2 run robot_calibration calibrate_camera.py --pattern 9x6 --square 0.025 \
  --views 25 --output ~/robot-calibration/camera_info.yaml
```

操作要点：
- 把标定板放在镜头前约 0.3–1.0 m，**缓慢**移动/倾斜（约 30°–45°），覆盖画面四角和中心；
  不要只在中间平移。
- 每个视角停留约 0.5 s，工具会自动抓取 25 个清晰视角（存到
  `~/robot-calibration/camera_views/view_XX.png`）。
- 看到 `RMS reprojection error` 小于 1.0 px 视为合格；输出 `camera_info.yaml`（ROS
  CameraInfo YAML，可给 AV 的 `camera_info_url` 加载）与 `camera_calibration.yaml`
  （含 RMS，供 `build_calibration_record.py` 使用）。

离线重算与自检：

```bash
ros2 run robot_calibration calibrate_camera.py --from-images ~/robot-calibration/camera_views \
  --pattern 9x6 --square 0.025 --output ~/robot-calibration/camera_info.yaml
ros2 run robot_calibration calibrate_camera.py --self-test
```

## 4. IMU 零偏与六面标定

```bash
# 4.1 静态零偏（必须，静止 30 s）
ros2 run robot_calibration calibrate_imu.py --mode static --seconds 30 \
  --output ~/robot-calibration/imu_calibration.yaml

# 4.2 六面标定（可选，推荐；修正加速度零偏与比例）
ros2 run robot_calibration calibrate_imu.py --mode sixpos --seconds 2.5 \
  --output ~/robot-calibration/imu_calibration.yaml
```

- 工具订阅 `/robot_webrtc/av/imu_debug`（rad/s → 内部换算 dps）；输出 `gyro_bias_dps`、
  `gyro_noise_dps`、`accel_bias_mps2`、`accel_scale`、`axis_rotation`、`rate_hz`。
- 静态时加速度模长应接近 9.81（±0.3 内）；六面标定按提示把模块翻转，使对应轴朝上/朝下。

## 5. 相机–IMU 外参与时间偏移标定

需要标定板 + 相机 + IMU 一起运动，把标定模式和图像/IMU 录成 bag：

```bash
ros2 bag record /robot_webrtc/av/image_raw /robot_webrtc/av/imu_debug \
  -o ~/robot-calibration/cam_imu_bag
```

手持整个相机-IMU 模组，让标定板始终完整出现在画面里，绕三个轴**平滑**来回转动约
15–30 秒（角速度约 0.5–1.5 rad/s，不要猛甩，避免运动模糊），Ctrl-C 停止录制后计算：

```bash
ros2 run robot_calibration calibrate_camera_imu.py \
  --bag ~/robot-calibration/cam_imu_bag \
  --camera-info ~/robot-calibration/camera_info.yaml \
  --pattern 9x6 \
  --output ~/robot-calibration/camera_imu.yaml
ros2 run robot_calibration calibrate_camera_imu.py --self-test
```

输出 `time_offset_sec`、`R_optical_imu`（EIS 运行时使用）、`axis_rotation`、
`residual_rms_rad_s`、`pairs` 等；`residual_rms_rad_s` 应明显小于
`mean_angular_speed_rad_s`，`pairs` 至少 15。

## 6. 合并并加载版本化标定 YAML

```bash
ros2 run robot_calibration build_calibration_record.py \
  --base-record tools/webrtc/media/eis_calibration_record.json \
  --camera-info ~/robot-calibration/camera_info.yaml \
  --camera-calibration ~/robot-calibration/camera_calibration.yaml \
  --imu ~/robot-calibration/imu_calibration.yaml \
  --camera-imu ~/robot-calibration/camera_imu.yaml \
  --output ~/robot-calibration/calibration.yaml
ros2 run robot_calibration show_calibration.py ~/robot-calibration/calibration.yaml
```

- 输出 schema `robot-calibration-v1`，顶层 `calibration_version` 默认由 UTC 时间 +
  内容哈希生成，也可 `--version <版本>` 指定。
- 只读数据/曝光时序仍缺时记录 `complete: false` 并列出 `missing_fields`；这不影响加载
  与标定版本可见，但 EIS 会按设计保持旁路（完整启用验收见票 24）。
- 部署时把 `calibration.yaml` 放到持久数据目录
  `/var/lib/robot_webrtc/calibration/calibration.yaml`（用户态可放
  `~/robot-calibration/calibration.yaml`）；`run_av.sh` 会在该文件存在时自动传
  `calibration_file:=...`。重新启动运行时 AV：

```bash
# 停止标定模式（Ctrl-C），恢复运行时服务
sudo systemctl start robot_webrtc_av.service
# 或手工：
ros2 launch robot_webrtc robot_webrtc.launch.py \
  calibration_file:=/home/cat/robot-calibration/calibration.yaml
```

验证标定版本可见：

- AV `/diagnostics`：`calibration.mode`、`calibration.loaded`、`calibration.complete`、
  `calibration.version`、`calibration.missing_fields`、`frame.calibration_version`；
- Data `telemetry-state`（Web 遥测）：`health.calibration_version`；
- 标定模式下 `camera_info` 使用标定 YAML 的 K/D；EIS 启用时使用 `K_stab`。

## 7. 常见问题

| 现象 | 原因/处理 |
|---|---|
| 启动 AV 报 `device lock is held by another process` | 运行时 AV 或另一标定进程还在运行；先停 `robot_webrtc_av.service` 或结束旧进程 |
| `VIDIOC_S_FMT NV12 failed` / 设备忙 | 旧 `eis-live` 或其它进程占用 `/dev/video11` |
| `calibration.imu_debug_published=0` | `/dev/i2c-3` 权限/驱动未就绪，或 `imu_debug` 无订阅者；检查 `calibration.imu_debug_topic` |
| `calibrate_camera.py` 抓不到视角 | 光照不足/反光/标定板未完整入画/`--square` 或 `--pattern` 不对 |
| `calibrate_camera_imu.py` 报 `only N checkerboard poses` | 录包时标定板没有一直完整可见，或转动过快模糊；重录 |
| `calibration.complete=false` | 看 `calibration.missing_fields`；`per_frame_exposure_time` 缺失时 EIS 保持旁路 |
| 外参旋转残差大 | 确认标定时 IMU 无其它进程争用（标定模式独占），转动平滑且标定板完整可见 |

## 8. 硬件/驱动层已知边界（未实施）

- **采集链路**：V4L2 multi-planar DMABUF（`/dev/dma_heap/cma`）+ RGA；V4L2 到 RGA 零拷贝，
  调试图像发布仍需一次 CPU 拷贝。
- **ISP/3A**：`rkaiq_3A_server` 使用 IQ 文件；V4L2 mainpath 只暴露 Image Processing
  Controls，手动曝光/3A 切换需走 rkaiq/ISP 参数 ioctl，当前保持自动 3A。
- **IMU 驱动**：Rockchip `sensor-dev` 在 probe 末尾固定 `poll_delay_ms`；AV 直读
  `/dev/i2c-3`（1 kHz ODR、DLPF 42 Hz、±500 dps、±2 g），实测约 588 Hz。
- **同步**：软件时间戳 + 离线偏移标定；硬件微秒级同步需额外触发线/硬件时间戳支持。
- **逐帧曝光时间**：`/dev/v4l-subdev2` 的 `V4L2_CID_EXPOSURE` 在流式采集时被 rkaiq AE
  覆盖，非特权 AV 进程拿不到逐帧曝光元数据；在票 24 接入 rkaiq/ISP 3A 或手动曝光模式前，
  `per_frame_exposure_time` 保持缺失、EIS 保持旁路。
