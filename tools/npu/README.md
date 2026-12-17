# RKNN YOLOv8n（RK3588）

`robot_ai/object_detector_node` 使用 RKNN Model Zoo 的 YOLOv8n 优化 ONNX：模型暴露
9 个原始 head 张量（3 个尺度 × {box, class, score_sum}），由
`app/src/robot_ai/src/yolo_postprocess.cpp` 在 CPU 上完成 DFL 解码与 NMS。
仓库原有的 `yolov8n.onnx` 是 Ultralytics 默认导出（单个 `[1, 84, 8400]` 输出），
不能直接用于当前检测器；转换脚本会拒绝它。

## 文件

| 文件 | 说明 |
|---|---|
| `yolov8n_rknn_model_zoo.onnx` | RKNN Model Zoo v2.3.0 优化 ONNX，12,650,184 B；转换输入 |
| `convert_yolov8_to_rknn.py` | 校验 9 输出契约并导出 `target_platform=rk3588` 的 RKNN |
| `yolov8n_fp16_rk3588.rknn` | 最近一次导出的 FP16 模型，7,607,625 B；已复制到 `app/src/robot_ai/model/` |
| `bench_cpu.py` | 在 RK3588 CPU 上用 onnxruntime 测同一 ONNX 的参考耗时 |

ONNX 来源（官方 `download_model.sh`）：

```text
https://ftrg.zbox.filez.com/v2/delivery/data/95f00b0fc900458ba134f8b180b3f7a1/examples/yolov8/yolov8n.onnx
```

模型来自 Ultralytics YOLOv8n（AGPL-3.0）；RKNN Model Zoo 只做图优化与导出，不改变权重语义。

## 转换环境

转换在 x86_64 主机上进行，RK3588 板端只运行 `librknnrt.so`。已验证环境：

- Python 3.10
- RKNN-Toolkit2 2.3.0（`rknn-toolkit2==2.3.0`）
- numpy 1.26.4、onnx 1.14.1、onnxruntime 1.16.0、protobuf 4.25.4、torch 2.2.0+cpu
- `pip check` 无冲突；CPU 版 torch 可从 `https://download.pytorch.org/whl/cpu` 安装，
  避免为转换拉取数 GB 的 CUDA 依赖

```bash
python3 -m venv ~/rknn-venv
~/rknn-venv/bin/pip install rknn-toolkit2==2.3.0
~/rknn-venv/bin/pip install protobuf==4.25.4
```

如果 pip 解析到 CUDA 版 torch，可改用 `--no-deps` 安装 toolkit，再按上表显式安装依赖
（转换 ONNX 不需要 GPU）。

## 导出与校验

```bash
cd tools/npu
~/rknn-venv/bin/python convert_yolov8_to_rknn.py \
  --onnx yolov8n_rknn_model_zoo.onnx \
  --output yolov8n_fp16_rk3588.rknn
```

脚本在构建前检查 ONNX 输入 `(1,3,640,640)` 和 9 个输出形状；导出的 RKNN 再用 PC 仿真
推理确认 9 个输出。FP16 不需要校准数据。INT8 需要代表性校准图片列表：

```bash
~/rknn-venv/bin/python convert_yolov8_to_rknn.py --int8 --dataset calib.txt
```

当前未提供 INT8 模型，因为仓库没有可追溯的校准数据集。

RKNN-Toolkit2 的导出**不是逐字节确定性的**：相同输入/配置重复导出，SHA256 可能不同；
应校验目标平台、输入/输出契约和板端推理，而不是比较文件哈希。最近一次导出的模型
SHA256 为 `6044e5479c0fad141177ecd7e0863ae78f6e81fd79e56b9d70b222d1c243fa82`。

## 部署到 RK3588

板端需要与 Toolkit 2.3.0 匹配的 `librknnrt.so`（Rockchip `rknpu2` 2.3.0）：

```bash
sudo install -m 0644 librknnrt.so /usr/local/lib/librknnrt.so
sudo install -m 0644 rknn_api.h /usr/local/include/rknn_api.h
sudo ldconfig
```

`robot_ai/CMakeLists.txt` 在 `/usr/lib`、`/usr/local/lib`、`/usr/lib/aarch64-linux-gnu`
找到 `librknnrt` 才构建 `object_detector_node`；否则只构建深度投影节点。模型通过
`ai.launch.py` 传入，也可用 `-p model_path:=...` 覆盖；相对路径按 `robot_ai` share 解析。

## 2026-12-17 板端实测（LubanCat-5，RK3588）

- 内核驱动：`RKNPU driver: v0.9.8`；NPU 设备 `/sys/class/drm/renderD129`
- 运行时：`/usr/local/lib/librknnrt.so` 2.3.0
- 检测器日志：`Model: 640x640, 9 outputs, quant=0`，`Init OK: 640x640, 1 inputs, 9 outputs`
- 30 fps IMX415 `/image_raw` 输入下，`engine_.run` 约 42–43 ms/帧；5 s 内处理 98 帧
  （约 20 帧/s，含前后处理与等待）；检测结果正常发布到 `/detections`
- 证据：`docs/workflow/evidence/2026-12-17/board-rknn-detector.log`、
  `board-rknn-camera.log`、`docs/workflow/evidence/2026-12-17/target-jazzy-rknn-astra.md`
