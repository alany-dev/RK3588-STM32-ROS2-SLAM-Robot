# 感知后处理基准（票 05）

metric3d 风格 3D 后处理在 RK3588 A55 上的实测基准：路面 RANSAC、mask 中位深度、框底接触 hybrid、`r` 推回与 Theil–Sen 世界速度。所有数字来自 LubanCat-5（RK3588，8 核：CPU0–3 A55 @1.8 GHz / CPU4–7 A76 @2.304 GHz，Ubuntu 24.04.5，g++ 13.3.0），单核绑定 `taskset -c 0`（A76 用 `-c 4`），每档 20 pass × 45 帧。

## 结论速览

| 项目 | 结果 |
|---|---|
| A55 -O3 单帧后处理 | **p50 2338.9 µs / p95 2389.2 µs**（目标 2–5 ms/帧，达标） |
| A55 -O2 单帧后处理 | p50 3207.2 µs / p95 3211.1 µs |
| A76 -O2 单帧后处理 | p50 994.8 µs / p95 1000.8 µs |
| 阶段占比（A55 -O3） | 路面 RANSAC 1542.4 µs、目标 726.0 µs、速度 79.3 µs（每帧） |
| C++ 与 NumPy 参考一致性 | 45 帧 **0 mismatch**，最大绝对差 < 5e-5（m/rad 量级） |
| 平面拟合 | 45/45 帧有效，内点率均值 0.9860，d0 绝对误差均值 0.71 mm / 最大 2.07 mm |
| 目标定位（vs 合成真值） | 236 个有效目标，位置误差 p50 0.327 m / p90 1.144 m / max 1.847 m（误差集中在 z 向远距低估） |
| 速度（Theil–Sen） | 94 个有效估计，误差 p50 0.041 m/s / p90 0.243 m/s / max 0.455 m/s |

## 目录

- `src/gen_fixture.py` — 确定性合成 fixture 生成器（`PPFIX1` 二进制 + truth JSON）。
- `src/postprocess_reference.py` — 同算法 NumPy 参考实现，用作 C++ 一致性对照。
- `src/postprocess.hpp` — C++17 后处理本体（头文件实现，便于板端/VM 直接编译）。
- `src/postprocess_bench.cpp` — 基准驱动：读 fixture、单帧后处理、逐帧计时与阶段分解。
- `src/analyze_results.py` — 一致性、精度与补偿残差研究汇总（`perception-postprocess-analysis-v1`）。
- `src/review_thresholds.py` — 位姿补偿默认阈值复核（`perception-threshold-review-v1`）。
- `results/bench_o2_c0.json` / `bench_o3_c0.json` / `bench_o2_c4.json` — 板端原始计时（A55 -O2、A55 -O3、A76 -O2）。
- `results/analysis.json` — 一致性 + 精度 + 残差研究汇总。
- `results/pose_compensation_thresholds.json` — 阈值复核结论。
- `results/fixture_truth.json` — 与 fixture 配套的真值（固定种子，可复现）。

## Fixture

384×216（1536×864 的 1/4 网格），fx=fy=300 px、cx=192、cy=108、相机高 0.8 m、10 fps、45 帧共 4.5 s。自车 vx=0.1 m/s、vz=0.5 m/s。8 个目标（4 车、3 人、1 自行车），深度图含地面平面、高斯噪声、离群点与被近处目标遮挡的区域。mask 只在被射线命中处填充，因此被遮挡目标 `mask_px=0`（视为无效目标，不参与精度统计）。

真值 schema 为 `perception-fixture-truth-v1`；fixture 用 LCG 固定种子，C++ 与 NumPy 共用同一随机序列，保证逐位可复现。

## 算法要点

1. **路面 RANSAC**：只在 `cy+8` 以下、所有目标 mask 之外的像素取候选，最多 600 点、80 次迭代、内点阈值 0.08 m；法向与竖直方向夹角需 < 25°；取最大内点集后用协方差最小特征向量做最小二乘精化，得到平面 `n·p + d0 = 0`。
2. **mask 中位深度**：对每个检测框内的 mask 像素做 3×3 腐蚀，剔除深度无效值后取中位数，反投影得 `(x_e, y_e, z_e)`。
3. **框底接触 hybrid**：用检测框底边中点与平面求交得 `(gx, gz)`；当平面有效、未触底、`gz ≤ 40 m` 且 `|gz/z_e − 1| ≤ 0.5` 时采用接触点，否则退回深度中位。
4. **`r` 推回**：车类（COCO 2/5/7）向相机方向推 1.25 m（hybrid）或 0.5 m（depth），其他类为 0；沿目标到相机的水平方向推。
5. **Theil–Sen 速度**：3 s 滑窗、至少 6 个样本、覆盖率 ≥ 0.8、最大间隔 ≤ 0.7 s；对全部样本对求斜率取中位数，得到世界系 `vx, vz`。

## 复现

```bash
# 1. 生成 fixture 与真值
python3 tools/perception/src/gen_fixture.py --out /tmp/pp/fixture.bin --truth /tmp/pp/truth.json

# 2. NumPy 参考
python3 tools/perception/src/postprocess_reference.py --fixture /tmp/pp/fixture.bin --out /tmp/pp/ref.json

# 3. 编译并跑 C++ 基准（板端用 taskset 绑核）
g++ -O3 -std=c++17 -Wall -Wextra -o /tmp/pp/postprocess_bench tools/perception/src/postprocess_bench.cpp
taskset -c 0 /tmp/pp/postprocess_bench --fixture /tmp/pp/fixture.bin --out /tmp/pp/bench.json --reps 20

# 4. 一致性 + 精度 + 残差研究
python3 tools/perception/src/analyze_results.py --ref /tmp/pp/ref.json --bench /tmp/pp/bench.json \
    --truth /tmp/pp/truth.json --out /tmp/pp/analysis.json

# 5. 阈值复核
python3 tools/perception/src/review_thresholds.py --analysis /tmp/pp/analysis.json \
    --out /tmp/pp/pose_compensation_thresholds.json
```

板端 A76 档用 `taskset -c 4`；`-O2` / `-O3` 通过编译参数切换，结果分别对应 `bench_o2_c4.json`、`bench_o3_c0.json` 等文件。

## 位姿补偿阈值复核

复核对象是票 14 研究笔记（`.scratch/robot-webrtc/research/perception-postprocess-compensation.md` §4.1–4.4）的默认阈值：2 px 实线 / 2–8 px 降级虚线 / >8 px 不画、地图与结构化补偿残差预算 0.2 m、结果 TTL 300 ms、速度过期 `τ=0.5 s`、`age>1.0 s` 停止预测。

结论：**全部保留，无默认值调整**（`adjusted_defaults: []`）。关键量化依据：

- 2 px 在 10/20/40 m 分别是 16.7/33.3/66.7 mm；8 px 是 66.7/133.3/266.7 mm。
- 匀速模型（1σ，σ_v=0.472 m/s、a=3 m/s²）在 100 ms 的残差为 0.050 m（10 m 处 5.9 px），300 ms 为 0.196 m（23.5 px）；p90 速度（2.06 m/s）下 100 ms 即 0.207 m（24.8 px）。
- 因此 2 px 对移动目标在 ego-only 补偿下不可达：行人 10 m 处约 11 ms 就超 2 px。2 px 只能作为「匹配采集帧」或带目标预测时的门控，不是预测预算；这条以 `reject` 记录在决策表里。
- 平面拟合实测 d0 误差最大 2.07 mm，仅为 0.2 m 预算的 1.0%，说明预算主要花在 ego 位姿与深度误差上，不花在平面阶段。

## 票 20 生产实现一致性复核

`src/production_fixture_check.cpp` 直接调用生产代码 `app/src/robot_webrtc/src/av/perception/perception_postprocess.cpp`
（`estimate_road_plane` / `estimate_target_3d` / `estimate_theil_sen_speed`），按与 `postprocess_reference.py` 相同的
fixture/pose 约定输出 `perception-postprocess-bench-v1`，再由 `analyze_results.py` 对比参考实现与真值：

```bash
python3 tools/perception/src/gen_fixture.py --out /tmp/fixture.bin --truth /tmp/truth.json --seed 7
python3 tools/perception/src/postprocess_reference.py --fixture /tmp/fixture.bin --out /tmp/ref.json
g++ -O2 -std=c++17 -Iapp/src/robot_webrtc/include tools/perception/src/production_fixture_check.cpp \
  app/src/robot_webrtc/src/av/perception/perception_postprocess.cpp \
  app/src/robot_webrtc/src/av/perception/perception_compensation.cpp -o /tmp/production_fixture_check
/tmp/production_fixture_check --fixture /tmp/fixture.bin --out /tmp/prod.json
python3 tools/perception/src/analyze_results.py --ref /tmp/ref.json --bench /tmp/prod.json \
  --truth /tmp/truth.json --out /tmp/analysis.json
```

结果记录在 `results/ticket20_production_check.json`：45 帧 **0 mismatch**，最大绝对差 < 5e-8（输出精度量级）；
精度与票 05 基线一致（目标位置 p50 0.327 m / p90 1.144 m / max 1.847 m；速度 p50 0.041 / p90 0.243 m/s；
平面 d0 最大误差 2.07 mm）。像素门控/衰减/停止预测等补偿规则由
`app/src/robot_webrtc/test/unit/av/test_perception_processor.cpp` 单测覆盖；板端整链记录见
`tools/npu/yolo26/results/ablation/perception_system_smoke.md`。

## 局限

- Fixture 是**合成**的：平面、噪声、遮挡与类别分布都由脚本生成，不能替代真实 RKNN 推理 + 真实机器人场景的精度验证；这里验证的是算法实现、耗时与阈值自洽性。
- 精度误差主要集中在 z 向：20–30 m 目标被系统性低估约 0.8–0.9 m，属于合成深度生成器的远距特性，不应直接外推为实车精度。
- `valid_ratio` 65.6% 由 fixture 的遮挡规则决定（被遮挡目标 mask 为空），不是算法丢检。
- 未包含 EIS/标定链路；本基准只给默认阈值与基线，感知后处理/位姿补偿的生产实现仍属票 20。
