# 2026-12-17 RK3588/Jazzy 目标平台、RKNN 与 Astra 验收

> 决策：`docs/workflow/decisions.md` `D-2026-12-17-06`。

## 结论

- **目标平台 Jazzy 构建**：LubanCat-5（RK3588/aarch64，Ubuntu 24.04.5，ROS 2 Jazzy）
  新工作区 `/home/cat/work/robot-jazzy` 全量构建 9 个包通过。
- **RKNN**：用 RKNN-Toolkit2 2.3.0 从 RKNN Model Zoo 优化 ONNX 重新导出
  `target_platform=rk3588` FP16 模型；板端安装 `librknnrt.so` 2.3.0，`robot_ai`
  检测器在 NPU 上实测初始化 `640x640, 9 outputs, quant=0`，约 42–43 ms/帧。
- **Astra**：用 Orbbec 官方 OpenNI2 SDK 2.3.0.86 arm64 构建 `astra_camera` 驱动通过，
  `list_devices_node` 加载厂商库后输出 `Found 0 devices`。板端未连接 Astra 相机
  （`lsusb` 无 `0x2bc5`），因此**设备/图像/深度链路未验收**，只完成目标架构构建与
  SDK 加载。
- 未把构建、库加载或空枚举写作设备验收；未使用系统通用 OpenNI2 冒充 Orbbec SDK。

## 平台与工具

| 项 | 值 |
|---|---|
| 板端系统 | Ubuntu 24.04.5 LTS aarch64，Linux 6.1.172 |
| ROS | `/opt/ros/jazzy`（板端仅此发行版） |
| NPU 内核驱动 | `RKNPU driver: v0.9.8`；`/sys/class/drm/renderD129` 归属 `RKNPU` |
| 板端 RKNN 运行时 | `/usr/local/lib/librknnrt.so` 2.3.0（7,259,064 B） |
| 板端头文件 | `/usr/local/include/rknn_api.h` 2.3.0（`robot_ai` 仍使用仓库内兼容头） |
| 转换主机 | VMware Ubuntu 22.04 x86_64，Python 3.10，RKNN-Toolkit2 2.3.0 |
| 转换环境 | numpy 1.26.4、onnx 1.14.1、onnxruntime 1.16.0、protobuf 4.25.4、torch 2.2.0+cpu；`pip check` 无冲突 |
| Astra SDK | Orbbec 官方 OpenNI2 SDK 2.3.0.86 arm64（GitHub release `v2.3.0.86-beat6`） |
| Astra 驱动目录 | `/home/cat/work/astra-openni2`（SDK 的 `sdk/libs`，含 `libOpenNI2.so`、`OpenNI2/Drivers/liborbbec.so`） |

## 1. Jazzy 目标平台构建

板端命令：

```bash
cd /home/cat/work/robot-jazzy
source /opt/ros/jazzy/setup.bash
export ASTRA_CAMERA_BUILD_DRIVER=1
colcon build --symlink-install --parallel-workers 2 \
  --cmake-args -DOPENNI2_ROOT=/home/cat/work/astra-openni2 \
  --event-handlers console_cohesion+
```

结果（`board-colcon-build-full.log`）：

```text
Finished <<< robot_description
Finished <<< robot_ydlidar
Finished <<< astra_camera_msgs
Finished <<< robot_can_gateway
Finished <<< robot_bringup
Finished <<< robot_ai
Finished <<< robot_camera
Finished <<< robot_sim
Finished <<< astra_camera
Summary: 9 packages finished
```

功能测试（`board-tests.log`）：

- `robot_ai`：`test_depth_projection` 1/1 通过。
- `robot_can_gateway`：`can_protocol`、`motion_test_lease` 2/2 通过。
- `robot_can_gateway` 其余 6 项 ament lint（copyright/cpplint/lint_cmake/uncrustify/
  xmllint）失败，原因是仓库既有代码缺版权头、tab 缩进、launch XML 格式等；本轮未批量
  改写风格，功能测试通过。

### 本轮 Jazzy API / 构建修复

| 位置 | 问题 | 修复 |
|---|---|---|
| `robot_ai/src/object_detector_node.cpp`、`astra_camera/src/*.cpp`、`astra_camera/include/astra_camera/ob_camera_node.h`、`point_cloud_*.h` | Jazzy 只安装 `cv_bridge/cv_bridge.hpp`，旧 `cv_bridge.h` 不存在 | 改用 `.hpp` |
| `astra_camera/src/point_cloud_proc/*.cpp`、`include/.../point_cloud_*.h` | Jazzy `image_geometry` 头为 `pinhole_camera_model.hpp` | 改用 `.hpp` |
| `astra_camera/include/astra_camera/ros_param_backend.h`、`src/ros_param_backend.cpp` | Jazzy 参数回调类型改名 | 改用 `OnSetParametersCallbackType` |
| `astra_camera/include/astra_camera/constants.h` | 缺 `<cstdint>`，`uint32_t` 未定义 | 补 `#include <cstdint>` |
| `astra_camera/CMakeLists.txt` | 预先 `set(OPENNI2_LIBRARY "" CACHE ...)` 使 `find_library` 不再搜索；只查少数目录 | 移除空缓存预置；`OPENNI2_ROOT` 增加 `libs`、`sdk/libs` 搜索 |
| `robot_ai/src/object_detector_node.cpp` | 默认 `model_path` 是相对路径，直接 `ros2 run` 时找不到模型 | 用 `ament_index_cpp` 解析到 `robot_ai` share；补 package/CMake 依赖 |
| `robot_ai/src/object_detector_node.cpp` | 默认模型名 `yolov8n_fp16.rknn` 与实际安装文件不一致 | 改为 `yolov8n_fp16_rk3588.rknn` |

## 2. RKNN 重新导出与板端推理

### 模型来源与契约

- 仓库原 `tools/npu/yolov8n.onnx` 是 Ultralytics 默认单输出导出（`[1,84,8400]`），
  与 `robot_ai` 的 9 输出解码器不兼容；转换脚本现在会明确拒绝它。
- 新增 `tools/npu/yolov8n_rknn_model_zoo.onnx`（12,650,184 B），来自 RKNN Model Zoo
  v2.3.0 的 YOLOv8n 优化 ONNX；输入 `images (1,3,640,640)`，输出 9 个原始 head 张量。
- 导出命令：

```bash
cd tools/npu
~/rknn-venv/bin/python convert_yolov8_to_rknn.py \
  --onnx yolov8n_rknn_model_zoo.onnx \
  --output yolov8n_fp16_rk3588.rknn
```

结果（`rknn-convert-summary.log`）：

- `target_platform=rk3588`，FP16，compiler `2.3.0 (c949ad889d@2024-11-07T11:39:30)`
- 模型大小 7,607,625 B（7429.3 KB）
- PC 仿真输入 `(1,640,640,3) uint8`，输出 9 个 float32：
  `(1,64,80,80) (1,80,80,80) (1,1,80,80) (1,64,40,40) (1,80,40,40) (1,1,40,40)
  (1,64,20,20) (1,80,20,20) (1,1,20,20)`
- 最近一次导出 SHA256：`6044e5479c0fad141177ecd7e0863ae78f6e81fd79e56b9d70b222d1c243fa82`；
  已复制到 `app/src/robot_ai/model/yolov8n_fp16_rk3588.rknn`。
- RKNN-Toolkit2 导出不是逐字节确定性的：相同环境重复导出得到不同 SHA256，但输出
  契约一致。因此验收以目标平台、9 输出契约和板端推理为准，不比较哈希。
- 未提供 INT8 模型：仓库没有可追溯的校准数据集；脚本支持 `--int8 --dataset <txt>`。

### 板端安装与运行

```bash
# 板端安装运行时
sudo install -m 0644 librknnrt.so /usr/local/lib/librknnrt.so
sudo install -m 0644 rknn_api.h /usr/local/include/rknn_api.h
sudo ldconfig

# 构建
cd /home/cat/work/robot-jazzy
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select robot_ai

# 运行（相机节点 + 检测器；检测器默认模型路径已能解析到包 share）
ros2 run robot_camera camera_node --ros-args \
  -p video_device:=/dev/video11 -p max_fps:=30 -p sync_enabled:=false
ros2 run robot_ai object_detector_node --ros-args \
  -p image_topic:=/image_raw -p publish_annotated_image:=false
```

板端实测（`board-rknn-detector.log`、`board-rknn-camera.log`）：

```text
[camera] camera started: /dev/video11 1280x720 NV12->RGB8 (RGA), max_fps=30 ...
[camera] capture 299 published 150 (29.8 fps), sync_misses 0 ...
[object_detector] Loading RKNN model: .../share/robot_ai/model/yolov8n_fp16_rk3588.rknn
[rknn_engine] Input attr: fmt=1 type=1 n_dims=4 dims=[1,640,640,3] size=2457600 zp=0 scale=1.000000
[object_detector] Model: 640x640, 9 outputs, quant=0
[object_detector] Ready
[rknn_engine] Init OK: 640x640, 1 inputs, 9 outputs (quant=0)
[object_detector] 1 dets, 42.2 ms
[object_detector] 1 dets, 42.1 ms
```

5 s 内处理 98 帧（约 20 帧/s，含前后处理与等待）；30 fps 相机输入下检测器持续发布
`/detections`。COCO mAP 未重新评测；旧 README 的 ~90 ms / ~175 ms 数字不再作为当前值。

## 3. Astra 目标平台构建与 SDK 加载

使用 Orbbec 官方 OpenNI2 SDK 2.3.0.86 arm64：

```bash
# 主机侧解压 SDK 后，只同步 sdk/libs 到板端
rsync -az sdk/libs/ cat@192.168.0.10:/home/cat/work/astra-openni2/

# 板端构建
cd /home/cat/work/robot-jazzy
source /opt/ros/jazzy/setup.bash
export ASTRA_CAMERA_BUILD_DRIVER=1
colcon build --packages-select astra_camera --symlink-install \
  --cmake-args -DOPENNI2_ROOT=/home/cat/work/astra-openni2
source install/setup.bash
export OPENNI2_REDIST=/home/cat/work/astra-openni2
ros2 run astra_camera list_devices_node
```

结果（`board-colcon-build-astra.log`、`board-astra-list-devices.log`）：

```text
Finished <<< astra_camera [1min 27s]
ldd list_devices_node:
  /home/cat/work/astra-openni2/libOpenNI2.so
[INFO] [device_listener]: Found 0 devices
rc=0
lsusb Orbbec: none
```

- 驱动构建通过，且实际加载的是厂商 `libOpenNI2.so`；`OPENNI2_REDIST` 指向包含
  `OpenNI2/Drivers/liborbbec.so` 的目录。
- 板端没有 Astra 相机（`lsusb` 无 `0x2bc5`），枚举为 0，因此没有图像、深度、
  CameraInfo、时间戳或外参验收；这是硬件缺失，不是软件通过。
- 未设置 `ASTRA_CAMERA_BUILD_DRIVER=1` 时，`astra_camera` 配置为跳过驱动并正常构建；
  设置 `1` 但不提供 SDK 时，CMake 以明确错误退出（本轮最初即观察到该错误，随后
  传入官方 SDK 才通过）。

## 4. 改动文件（本轮新增/修改）

- Jazzy API 修复：`app/src/robot_ai/src/object_detector_node.cpp`、
  `app/src/robot_ai/CMakeLists.txt`、`app/src/robot_ai/package.xml`、
  `app/src/ros2_astra_camera/astra_camera/CMakeLists.txt`、
  `.../include/astra_camera/{constants.h,ob_camera_node.h,ros_param_backend.h,point_cloud_proc/point_cloud_xyz*.h}`、
  `.../src/{ros_param_backend.cpp,ob_camera_node.cpp,uvc_camera_driver.cpp,point_cloud_proc/point_cloud_xyz*.cpp}`。
- RKNN：`tools/npu/convert_yolov8_to_rknn.py`（9 输出校验、默认使用 Model Zoo ONNX、
  SHA 输出）、`tools/npu/bench_cpu.py`（去掉硬编码主机路径与过期 NPU 数字）、
  `tools/npu/yolov8n_rknn_model_zoo.onnx`、`tools/npu/yolov8n_fp16_rk3588.rknn`、
  `tools/npu/README.md`、`app/src/robot_ai/model/yolov8n_fp16_rk3588.rknn`。
- 文档：`README.md`、`tools/README.md`、`docs/workflow/decisions.md`。

## 5. 未完成 / 后续

- Astra 实机：需要接入 Astra 相机后验证 USB 枚举、图像/深度 topic、CameraInfo、
  时间戳/帧、内参与相对底盘外参；当前没有硬件。
- RKNN：未做 COCO mAP 复测与 INT8 量化；未测量三核 NPU 并发、不同输入分辨率或
  长时间稳定性。当前只验证 640×640 FP16 单帧推理与 30 fps 相机输入下的节点吞吐。
- Jazzy：板端全包构建通过；`robot_sim`/`robot_bringup` 等包在板端只是构建，
  仿真运行仍需 VMware Docker；GUI/RViz 交互未在本轮复验。
- 真车：E-stop 转向/云台改动未烧录、未实车验证，见
  `docs/workflow/evidence/2026-12-17/estop-steer-gimbal.md`。
