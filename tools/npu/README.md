# RK3588 NPU 感知模型工具链（YOLO26n-seg / YOLO26n-depth）

旧的检测运行时与转换脚本已退役删除；当前生产工具链是
**YOLO26n-seg + YOLO26n-depth**，要求 **RKNN-Toolkit2 / librknnrt 2.3.2+（< 2.5）**。

## 位置

- `tools/npu/yolo26/`：模型、导出/评测/基准脚本与结果（完整说明见
  [`tools/npu/yolo26/README.md`](yolo26/README.md)）。
  - `models/yolo26n-seg-rk3588.rknn`：YOLO26n-seg 640 letterbox FP16，UINT8 NHWC 输入；
  - `models/yolo26n-depth-rk3588.rknn`：YOLO26n-depth 768 stretch FP16，UINT8 NHWC 输入；
  - `models/yolo26n-depth-640x480-int8.rknn`：部署默认的 YOLO26n-depth 640×480 stretch INT8（ticket 19 PTQ，SHA256 `5b12e541…`，见 `results/ablation/wp0_bench.md`）；
  - `export_yolo26_rknn.py`：RKNN-Toolkit2 2.3.2 导出与 `export_manifest.json`；
  - `eval_seg_board.py` / `eval_depth_board.py` / `eval_coco.py`：板端精度评测；
  - `bench_rknn.cpp` / `rga_letterbox_test.cpp`：板端推理/内存/RGA 直写基准；
  - `seg_decode.*`、`prod_gate_*`、`rknn_quant_config.py` 等：解码参考、生产路径门与量化实验。
- 运行时消费方：`robot_webrtc_av` 的 `PerceptionStage`（参数
  `perception_seg_model` / `perception_depth_model`，默认指向
  `/opt/robot_webrtc/current/models/`）。

## 板端 runtime 2.3.2

```bash
sudo install -m 0644 librknnrt.so /usr/local/lib/librknnrt.so
sudo install -m 0644 rknn_api.h /usr/local/include/rknn_api.h
sudo ldconfig
```

无 sudo 的板端用户态验证使用 `/home/cat/.local/lib/librknnrt.so` 与
`/home/cat/.local/include/rknn_api.h`（见 `tools/npu/yolo26/README.md`）。
系统 `/usr/local/lib/librknnrt.so` 仍是 2.3.0 时，YOLO26n 2.3.2 导出的模型无法加载
（`rknn_init=-6`），部署前必须确认版本。

## 部署

版本化板端安装脚本 `deploy/board/install_release.sh` 会把
`tools/npu/yolo26/models/*.rknn` 复制到 `releases/<version>/models/`，并通过
`current/models` 提供；回滚只切换 `current`，模型随版本一起回退。
