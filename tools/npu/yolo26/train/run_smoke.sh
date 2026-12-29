#!/usr/bin/env bash
# WP5 GPU readiness / pruning / distillation smoke test runner.
# Run from local workstation: ssh -i ~/.ssh/robot_gpu_ai3090_ed25519 lj@192.168.188.2 'bash /hd_2t/lj/t19/scripts/run_smoke.sh'
set -euo pipefail
BASE=/hd_2t/lj/t19
PY=$BASE/venv/bin/python
W=$BASE/weights
D=$BASE/data/coco16
L=$BASE/logs
S=$BASE/scripts

# 1) structured pruning smoke (plain Conv + SPPF DepGraph roots; head outputs protected, round_to=16)
# YOLO26n-seg ratio 0.25 -> 9.945% params, Segment26 contract preserved
$PY -u $S/prune_smoke.py --model $W/yolo26n-seg.pt --ratio 0.25 --imgsz 640 \
  --round-to 16 --min-channels 64 --root-scope plain --device cpu \
  --out $L/prune_seg_n_p10.json --save $L/pruned_seg_n_p10.pt

# YOLO26n-depth ratio 0.50 -> 9.462% params, Depth contract preserved
$PY -u $S/prune_smoke.py --model $W/yolo26n-depth.pt --ratio 0.50 --imgsz 768 \
  --round-to 16 --min-channels 64 --root-scope plain --device cpu \
  --out $L/prune_depth_n_p10_r50.json --save $L/pruned_depth_n_p10_r50.pt

# 2) distillation smoke (teacher YOLO26m-seg -> student YOLO26n-seg / pruned student)
# 2 iterations, batch 2, 16-image COCO smoke set, task + feature + output distill losses
GPU=$(nvidia-smi --query-gpu=index,memory.free --format=csv,noheader,nounits | sort -t, -k2 -nr | head -1 | cut -d, -f1 | tr -d ' ')
CUDA_VISIBLE_DEVICES=$GPU $PY -u $S/distill_smoke.py \
  --teacher $W/yolo26m-seg.pt --student $W/yolo26n-seg.pt --data-root $D \
  --imgsz 640 --batch 2 --iters 2 --lr 1e-4 --device cuda:0 \
  --out $L/distill_seg_m_to_n_gpu.json

CUDA_VISIBLE_DEVICES=$GPU $PY -u $S/distill_smoke.py \
  --teacher $W/yolo26m-seg.pt --student $W/yolo26n-seg.pt \
  --student-checkpoint $L/pruned_seg_n_p10.pt --data-root $D \
  --imgsz 640 --batch 2 --iters 2 --lr 1e-4 --device cuda:0 \
  --out $L/distill_seg_m_to_pruned_gpu.json
