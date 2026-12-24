#!/usr/bin/env bash
# Final benchmark suite for tools/npu/yolo26/seg_decode optimization variants.
# Runs on RK3588 board in /home/cat/work/npu-bench/t19-bench/post_opt.
# CPU-only fixture decoding (no NPU/RKNN run, no /tmp/t19_npu.lock needed).
set -euo pipefail
cd /home/cat/work/npu-bench/t19-bench/post_opt
OUT=final
mkdir -p "$OUT"
LOG="$OUT/run.log"
: > "$LOG"

NYU="--det-file nyu_raw/nyu_det.f16 --proto-file nyu_raw/nyu_proto.f16 --src-w 1536 --src-h 864 --new-w 640 --new-h 360 --pad-l 0 --pad-t 140"
COCO="--det-file ../check/real/raw/1000_det.f16 --proto-file ../check/real/raw/1000_proto.f16 --src-w 640 --src-h 480 --new-w 640 --new-h 480 --pad-l 0 --pad-t 80"
ALL="--reuse-output 1 --fast-bilinear 1 --simd 1"
MODEL="--mask-mode model --reuse-output 1 --fast-bilinear 1 --simd 1"
PROTO="--mask-mode proto --reuse-output 1 --fast-bilinear 1 --simd 1"
T4A76="--threads 4 --worker-affinity a76"
T2A76="--threads 2 --worker-affinity a76"
T4ALL="--threads 4 --worker-affinity all"
T4A55="--threads 4 --worker-affinity a55"

{
  echo "=== environment ==="
  date -Is
  uname -a
  uptime
  echo "nproc=$(nproc)"
  for c in 0 4; do echo "cpu$c max_freq=$(cat /sys/devices/system/cpu/cpu$c/cpufreq/cpuinfo_max_freq) cur_freq=$(cat /sys/devices/system/cpu/cpu$c/cpufreq/scaling_cur_freq)"; done
  echo "models: yolo26n-seg-rk3588.rknn sha256=51be89fef0a11fa15573f381e7b52f3b6231e3f614f3daa768efdcd78cad9beb bytes=8280994"
  echo "binary(optimized, +fp16): $(sha256sum bin/seg_decode_test)"
  echo "binary(reference plain): $(sha256sum bin/seg_decode_test_plain)"
} | tee -a "$LOG"

run() {
  local bin="$1" name="$2" common="$3"; shift 3
  echo "--- $name" | tee -a "$LOG"
  taskset -c 4 bin/"$bin" bench $common "$@" --out "$OUT/$name.json" > /dev/null 2>>"$LOG" || true
  python3 - "$OUT/$name.json" <<'EOF' | tee -a "$LOG"
import json,sys
d=json.load(open(sys.argv[1]))
m=d["decode_ms"]
print(f"p50={m['p50']:.3f} p95={m['p95']:.3f} mean={m['mean']:.3f} dtype={d['detections']} mode={d['mask_mode']} th={d['threads']} simd={d['simd']} fast={d['fast_bilinear']} reuse={d['reuse_output']} conf={d['conf']}")
EOF
}

# --- NYU 1536x864 (99 dets/frame, ~7.95M mask px) ---
run seg_decode_test_plain nyu_base_plain_cpu4 "$NYU" --iters 60 --cpu 4
run seg_decode_test       nyu_base_fp16_cpu4  "$NYU" --iters 60 --cpu 4
run seg_decode_test_plain nyu_base_plain_profile_cpu4 "$NYU" --iters 15 --cpu 4 --profile 1
run seg_decode_test       nyu_base_fp16_profile_cpu4  "$NYU" --iters 15 --cpu 4 --profile 1
run seg_decode_test_plain nyu_base_plain_cpu0 "$NYU" --iters 20 --cpu 0
run seg_decode_test       nyu_reuse_cpu4 "$NYU" --iters 60 --cpu 4 --reuse-output 1
run seg_decode_test       nyu_fast_cpu4  "$NYU" --iters 60 --cpu 4 --fast-bilinear 1
run seg_decode_test       nyu_simd_cpu4  "$NYU" --iters 60 --cpu 4 --simd 1
run seg_decode_test       nyu_all_cpu4   "$NYU" --iters 60 --cpu 4 $ALL
run seg_decode_test       nyu_all_profile_cpu4 "$NYU" --iters 20 --cpu 4 $ALL --profile 1
run seg_decode_test       nyu_all_cpu0   "$NYU" --iters 20 --cpu 0 $ALL
run seg_decode_test       nyu_all_t2_a76 "$NYU" --iters 100 $ALL $T2A76
run seg_decode_test       nyu_all_t4_a76 "$NYU" --iters 100 $ALL $T4A76
run seg_decode_test       nyu_all_t4_all "$NYU" --iters 100 $ALL $T4ALL
run seg_decode_test       nyu_all_t4_a55 "$NYU" --iters 50 $ALL $T4A55
run seg_decode_test       nyu_model_cpu4 "$NYU" --iters 100 --cpu 4 $MODEL
run seg_decode_test       nyu_model_profile_cpu4 "$NYU" --iters 20 --cpu 4 $MODEL --profile 1
run seg_decode_test       nyu_model_cpu0 "$NYU" --iters 30 --cpu 0 $MODEL
run seg_decode_test       nyu_model_t2_a76 "$NYU" --iters 100 $MODEL $T2A76
run seg_decode_test       nyu_model_t4_a76 "$NYU" --iters 100 $MODEL $T4A76
run seg_decode_test       nyu_model_t4_a55 "$NYU" --iters 60 $MODEL $T4A55
run seg_decode_test       nyu_proto_cpu4 "$NYU" --iters 100 --cpu 4 $PROTO
run seg_decode_test       nyu_proto_profile_cpu4 "$NYU" --iters 30 --cpu 4 $PROTO --profile 1
run seg_decode_test       nyu_proto_cpu0 "$NYU" --iters 30 --cpu 0 $PROTO
run seg_decode_test       nyu_proto_t2_a76 "$NYU" --iters 100 $PROTO $T2A76
run seg_decode_test       nyu_proto_t4_a76 "$NYU" --iters 100 $PROTO $T4A76
run seg_decode_test       nyu_proto_t4_a55 "$NYU" --iters 100 $PROTO $T4A55
run seg_decode_test       nyu_conf025_image_cpu4 "$NYU" --iters 100 --cpu 4 $ALL --conf 0.25
run seg_decode_test       nyu_conf025_image_t4_a76 "$NYU" --iters 100 $ALL --conf 0.25 $T4A76
run seg_decode_test       nyu_conf025_model_t4_a76 "$NYU" --iters 100 $MODEL --conf 0.25 $T4A76
run seg_decode_test       nyu_conf025_proto_t4_a76 "$NYU" --iters 100 $PROTO --conf 0.25 $T4A76

# --- COCO fixture 1000 (640x480, 300 dets, ~1.54M mask px) ---
run seg_decode_test_plain coco_base_plain_cpu4 "$COCO" --iters 40 --cpu 4
run seg_decode_test       coco_base_fp16_cpu4  "$COCO" --iters 40 --cpu 4
run seg_decode_test       coco_base_plain_profile_cpu4 "$COCO" --iters 10 --cpu 4 --profile 1
run seg_decode_test       coco_all_cpu4   "$COCO" --iters 50 --cpu 4 $ALL
run seg_decode_test       coco_all_profile_cpu4 "$COCO" --iters 10 --cpu 4 $ALL --profile 1
run seg_decode_test       coco_all_t2_a76 "$COCO" --iters 100 $ALL $T2A76
run seg_decode_test       coco_all_t4_a76 "$COCO" --iters 100 $ALL $T4A76
run seg_decode_test       coco_all_t4_a55 "$COCO" --iters 50 $ALL $T4A55
run seg_decode_test       coco_model_cpu4 "$COCO" --iters 60 --cpu 4 $MODEL
run seg_decode_test       coco_model_t4_a76 "$COCO" --iters 100 $MODEL $T4A76
run seg_decode_test       coco_proto_cpu4 "$COCO" --iters 60 --cpu 4 $PROTO
run seg_decode_test       coco_proto_t4_a76 "$COCO" --iters 100 $PROTO $T4A76
run seg_decode_test       coco_conf025_image_cpu4 "$COCO" --iters 100 --cpu 4 $ALL --conf 0.25
run seg_decode_test       coco_conf025_image_t4_a76 "$COCO" --iters 100 $ALL --conf 0.25 $T4A76
run seg_decode_test       coco_conf025_model_t4_a76 "$COCO" --iters 100 $MODEL --conf 0.25 $T4A76
run seg_decode_test       coco_conf025_proto_t4_a76 "$COCO" --iters 100 $PROTO --conf 0.25 $T4A76

{
  echo "=== end environment ==="
  date -Is
  uptime
  for c in 0 4; do echo "cpu$c cur_freq=$(cat /sys/devices/system/cpu/cpu$c/cpufreq/scaling_cur_freq)"; done
} | tee -a "$LOG"
