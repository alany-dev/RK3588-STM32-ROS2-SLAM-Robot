#!/bin/bash
cd /home/cat/work/npu-bench/t19-bench || exit 1
mkdir -p wp0
P=/home/cat/work/npu-bench
S=$P/models/yolo26n-seg-rk3588.rknn
D=$P/models/yolo26n-depth-rk3588.rknn
SEGIN=$P/seg_in_640.rgb
DEPIN=$P/depth_in_768.rgb
COCOSEG=$P/t19-bench/inputs/coco139_640.rgb
COCODES=$P/t19-bench/inputs/coco139_768.rgb
LOCK=/tmp/t19_npu.lock
log() { echo "$(date +%H:%M:%S) $*" >> wp0/run.log; }
run() {
  name="$1"; shift
  log "START $name"
  flock -w 1800 "$LOCK" -c "$*" >> wp0/run.log 2>&1
  rc=$?
  log "END $name rc=$rc"
}
log "=== WP0 suite start ==="
run pool_post_2p2_auto_dup0_r1 "./bin/bench_rknn pool --seg-model $S --depth-model $D --seg-ctx 2 --depth-ctx 2 --seg-cores auto,auto --depth-cores auto,auto --fps 10 --seconds 15 --window 4 --dup 0 --post both --seg-input-file $SEGIN --depth-input-file $DEPIN --src-w 1536 --src-h 864 --depth-post-w 1536 --depth-post-h 864 --monitor-hz 1 --json wp0/pool_post_2p2_auto_dup0_r1.json"
run pool_post_2p2_auto_dup0_r2 "./bin/bench_rknn pool --seg-model $S --depth-model $D --seg-ctx 2 --depth-ctx 2 --seg-cores auto,auto --depth-cores auto,auto --fps 10 --seconds 15 --window 4 --dup 0 --post both --seg-input-file $SEGIN --depth-input-file $DEPIN --src-w 1536 --src-h 864 --depth-post-w 1536 --depth-post-h 864 --monitor-hz 1 --json wp0/pool_post_2p2_auto_dup0_r2.json"
run pool_none_2p2_auto_dup0_r1 "./bin/bench_rknn pool --seg-model $S --depth-model $D --seg-ctx 2 --depth-ctx 2 --seg-cores auto,auto --depth-cores auto,auto --fps 10 --seconds 12 --window 4 --dup 0 --post none --seg-input-file $SEGIN --depth-input-file $DEPIN --src-w 1536 --src-h 864 --monitor-hz 1 --json wp0/pool_none_2p2_auto_dup0_r1.json"
run pool_none_2p2_auto_dup0_r2 "./bin/bench_rknn pool --seg-model $S --depth-model $D --seg-ctx 2 --depth-ctx 2 --seg-cores auto,auto --depth-cores auto,auto --fps 10 --seconds 12 --window 4 --dup 0 --post none --seg-input-file $SEGIN --depth-input-file $DEPIN --src-w 1536 --src-h 864 --monitor-hz 1 --json wp0/pool_none_2p2_auto_dup0_r2.json"
run pool_none_2p2_auto_dup1_r1 "./bin/bench_rknn pool --seg-model $S --depth-model $D --seg-ctx 2 --depth-ctx 2 --seg-cores auto,auto --depth-cores auto,auto --fps 10 --seconds 12 --window 4 --dup 1 --post none --seg-input-file $SEGIN --depth-input-file $DEPIN --src-w 1536 --src-h 864 --monitor-hz 1 --json wp0/pool_none_2p2_auto_dup1_r1.json"
run pool_post_coco139_2p2_auto_dup0 "./bin/bench_rknn pool --seg-model $S --depth-model $D --seg-ctx 2 --depth-ctx 2 --seg-cores auto,auto --depth-cores auto,auto --fps 10 --seconds 10 --window 4 --dup 0 --post both --seg-input-file $COCOSEG --depth-input-file $COCODES --src-w 640 --src-h 426 --depth-post-w 1536 --depth-post-h 864 --monitor-hz 1 --json wp0/pool_post_coco139_2p2_auto_dup0.json"
run single_seg_post_core0 "./bin/bench_rknn single --model $S --core 0 --runs 30 --warmup 5 --post seg --input-file $SEGIN --src-w 1536 --src-h 864 --json wp0/single_seg_post_core0.json"
run single_depth_post_core0 "./bin/bench_rknn single --model $D --core 0 --runs 20 --warmup 3 --post depth --input-file $DEPIN --depth-post-w 1536 --depth-post-h 864 --json wp0/single_depth_post_core0.json"
run single_seg_core7 "./bin/bench_rknn single --model $S --core 7 --runs 80 --warmup 10 --json wp0/single_seg_core7.json"
run single_depth_core7 "./bin/bench_rknn single --model $D --core 7 --runs 50 --warmup 10 --json wp0/single_depth_core7.json"
run pool_none_2p2_core7_dup0 "./bin/bench_rknn pool --seg-model $S --depth-model $D --seg-ctx 2 --depth-ctx 2 --seg-cores 7,7 --depth-cores 7,7 --fps 10 --seconds 10 --window 4 --dup 0 --post none --seg-input-file $SEGIN --depth-input-file $DEPIN --src-w 1536 --src-h 864 --monitor-hz 1 --json wp0/pool_none_2p2_core7_dup0.json"
run pool_none_3p3_core7_dup0 "./bin/bench_rknn pool --seg-model $S --depth-model $D --seg-ctx 3 --depth-ctx 3 --seg-cores 7,7,7 --depth-cores 7,7,7 --fps 10 --seconds 10 --window 4 --dup 0 --post none --seg-input-file $SEGIN --depth-input-file $DEPIN --src-w 1536 --src-h 864 --monitor-hz 1 --json wp0/pool_none_3p3_core7_dup0.json"
run pool_none_3p3_auto_dup0 "./bin/bench_rknn pool --seg-model $S --depth-model $D --seg-ctx 3 --depth-ctx 3 --seg-cores auto,auto,auto --depth-cores auto,auto,auto --fps 10 --seconds 10 --window 4 --dup 0 --post none --seg-input-file $SEGIN --depth-input-file $DEPIN --src-w 1536 --src-h 864 --monitor-hz 1 --json wp0/pool_none_3p3_auto_dup0.json"
run batch_seg_b1 "./bin/bench_rknn batch --model $S --batch 1 --cores auto --seconds 5 --warmup 2 --input-file $SEGIN --json wp0/batch_seg_b1.json"
run batch_seg_b2 "./bin/bench_rknn batch --model $S --batch 2 --cores auto,auto --seconds 5 --warmup 2 --input-file $SEGIN --json wp0/batch_seg_b2.json"
run batch_seg_b3 "./bin/bench_rknn batch --model $S --batch 3 --cores auto,auto,auto --seconds 5 --warmup 2 --input-file $SEGIN --json wp0/batch_seg_b3.json"
log "=== WP0 suite done ==="
