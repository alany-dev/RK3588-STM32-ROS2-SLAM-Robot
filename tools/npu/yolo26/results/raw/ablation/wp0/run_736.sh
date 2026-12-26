#!/bin/bash
cd /home/cat/work/npu-bench/t19-bench || exit 1
P=/home/cat/work/npu-bench
S=$P/models/yolo26n-seg-rk3588.rknn
D736=$P/t19-depth/models/n_depth_736x416_stretch_int8_c32_nyu.rknn
SEGIN=$P/seg_in_640.rgb
DEPIN736=$P/t19-bench/inputs/depth_in_736x416.rgb
LOCK=/tmp/t19_npu.lock
BIN=./bin/bench_rknn_v4
log() { echo "$(date +%H:%M:%S) $*" >> wp0/rerun736.log; }
run() {
  name="$1"; shift
  log "START $name"
  flock -w 1800 "$LOCK" -c "$*" >> wp0/rerun736.log 2>&1
  rc=$?
  log "END $name rc=$rc"
}
log "=== rerun 736x416 start ==="
run cand_2p2_sfp16_d736i8 "$BIN pool --seg-model $S --depth-model $D736 --seg-ctx 2 --depth-ctx 2 --seg-cores auto,auto --depth-cores auto,auto --fps 10 --seconds 10 --window 4 --dup 0 --post both --seg-input-file $SEGIN --depth-input-file $DEPIN736 --src-w 1536 --src-h 864 --depth-post-w 1536 --depth-post-h 864 --monitor-hz 1 --json wp0/cand_2p2_sfp16_d736i8.json"
run cand_1p2_sfp16_d736i8 "$BIN pool --seg-model $S --depth-model $D736 --seg-ctx 1 --depth-ctx 2 --seg-cores auto --depth-cores auto,auto --fps 10 --seconds 10 --window 4 --dup 0 --post both --seg-input-file $SEGIN --depth-input-file $DEPIN736 --src-w 1536 --src-h 864 --depth-post-w 1536 --depth-post-h 864 --monitor-hz 1 --json wp0/cand_1p2_sfp16_d736i8.json"
log "=== rerun 736x416 done ==="
