#!/bin/bash
cd /home/cat/work/npu-bench/t19-bench || exit 1
P=/home/cat/work/npu-bench
S=$P/models/yolo26n-seg-rk3588.rknn
D768=$P/t19-depth/models/n_depth_768_stretch_int8_c32_nyu.rknn
D736=$P/t19-depth/models/n_depth_736x416_stretch_int8_c32_nyu.rknn
SEGIN=$P/seg_in_640.rgb
DEPIN768=$P/depth_in_768.rgb
DEPIN736=$P/t19-bench/inputs/depth_in_736x416.rgb
LOCK=/tmp/t19_npu.lock
BIN=./bin/bench_rknn_v2
log() { echo "$(date +%H:%M:%S) $*" >> wp0/cand.log; }
run() {
  name="$1"; shift
  log "START $name"
  flock -w 1800 "$LOCK" -c "$*" >> wp0/cand.log 2>&1
  rc=$?
  log "END $name rc=$rc"
}
log "=== candidate suite start ==="
run cand_2p2_sfp16_d768i8 "$BIN pool --seg-model $S --depth-model $D768 --seg-ctx 2 --depth-ctx 2 --seg-cores auto,auto --depth-cores auto,auto --fps 10 --seconds 10 --window 4 --dup 0 --post both --seg-input-file $SEGIN --depth-input-file $DEPIN768 --src-w 1536 --src-h 864 --depth-post-w 1536 --depth-post-h 864 --monitor-hz 1 --json wp0/cand_2p2_sfp16_d768i8.json"
run cand_1p2_sfp16_d768i8 "$BIN pool --seg-model $S --depth-model $D768 --seg-ctx 1 --depth-ctx 2 --seg-cores auto --depth-cores auto,auto --fps 10 --seconds 10 --window 4 --dup 0 --post both --seg-input-file $SEGIN --depth-input-file $DEPIN768 --src-w 1536 --src-h 864 --depth-post-w 1536 --depth-post-h 864 --monitor-hz 1 --json wp0/cand_1p2_sfp16_d768i8.json"
run cand_2p2_sfp16_d736i8 "$BIN pool --seg-model $S --depth-model $D736 --seg-ctx 2 --depth-ctx 2 --seg-cores auto,auto --depth-cores auto,auto --fps 10 --seconds 10 --window 4 --dup 0 --post both --seg-input-file $SEGIN --depth-input-file $DEPIN736 --src-w 1536 --src-h 864 --depth-post-w 1536 --depth-post-h 864 --monitor-hz 1 --json wp0/cand_2p2_sfp16_d736i8.json"
run cand_1p2_sfp16_d736i8 "$BIN pool --seg-model $S --depth-model $D736 --seg-ctx 1 --depth-ctx 2 --seg-cores auto --depth-cores auto,auto --fps 10 --seconds 10 --window 4 --dup 0 --post both --seg-input-file $SEGIN --depth-input-file $DEPIN736 --src-w 1536 --src-h 864 --depth-post-w 1536 --depth-post-h 864 --monitor-hz 1 --json wp0/cand_1p2_sfp16_d736i8.json"
run cand_single_d768i8_post "$BIN single --model $D768 --core 0 --runs 20 --warmup 3 --post depth --input-file $DEPIN768 --depth-post-w 1536 --depth-post-h 864 --json wp0/cand_single_d768i8_post.json"
run cand_single_d736i8_post "$BIN single --model $D736 --core 0 --runs 20 --warmup 3 --post depth --input-file $DEPIN736 --depth-post-w 1536 --depth-post-h 864 --json wp0/cand_single_d736i8_post.json"
log "=== candidate suite done ==="
