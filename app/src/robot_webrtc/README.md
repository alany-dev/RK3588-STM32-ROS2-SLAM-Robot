# robot_webrtc

`robot_webrtc` 是 WebRTC AV/Data 两个 ROS 2 可执行文件的单包骨架：

- `robot_webrtc_av`：AV 节点入口；
- `robot_webrtc_data`：Data 节点入口；
- `launch/robot_webrtc.launch.py`：`use_av` / `use_data` / `robot_id` 参数；
- `config/robot_webrtc.yaml`：节点基础参数；
- CMake 构建时探测 RKNN、MPP、RGA、ALSA、Opus、libdatachannel、OpenCV、FFmpeg 可选依赖，
  编译期结果写入 `robot_webrtc/features.hpp`，节点启动日志会打印可用性汇总。

媒体采集/EIS/编码、控制仲裁/遥测和 WebRTC 传输由后续票实现；本包当前只提供可构建、可启动的
节点骨架，不把可选依赖作为构建硬依赖。

## 构建与测试

```bash
colcon build --base-paths app/src --packages-select robot_webrtc
source install/setup.bash
ros2 launch robot_webrtc robot_webrtc.launch.py use_av:=true use_data:=true robot_id:=robot
colcon test --packages-select robot_webrtc
```

本机（x86 开发环境）缺少 RKNN/MPP/RGA/Opus/libdatachannel 时构建仍会通过，启动日志会把缺失项标成 `missing`。

## VPS 信令与 Web 开发栈

`deploy/vps/` 提供 Docker Compose 开发栈，部署与验证命令见 `deploy/vps/README.md`；控制台静态资源位于仓库根 `web/`，由 Caddy 同源提供 HTTPS/WSS。
