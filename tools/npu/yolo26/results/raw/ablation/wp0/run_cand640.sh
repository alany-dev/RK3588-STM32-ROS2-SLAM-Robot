#!/bin/bash
cd /home/cat/work/npu-bench/t19-bench || exit 1
P=/home/cat/work/npu-bench
S=$P/models/yolo26n-seg-rk3588.rknn
D640=$P/t19-depth/models/n_depth_640x480_stretch_int8_c32_nyu.rknn
SEGIN=$P/seg_in_640.rgb
DEPIN640=$P/t19-bench/inputs/depth_in_640x480.rgb
LOCK=/tmp/t19_npu.lock
BIN=./bin/bench_rknn_v4
log() { echo "$(date +%H:%M:%S) $*" >> wp0/cand640.log; }
run() {
  name="$1"; shift
  log "START $name"
  flock -w 1800 "$LOCK" -c "$*" >> wp0/cand640.log 2>&1
  rc=$?
  log "END $name rc=$rc"
}
log "=== candidate 640x480 start ==="
run cand_640x480_2p2_auto_post "$BIN pool --seg-model $S --depth-model $D640 --seg-ctx 2 --depth-ctx 2 --seg-cores auto,auto --depth-cores auto,auto --fps 10 --seconds 10 --window 4 --dup 0 --post both --seg-input-file $SEGIN --depth-input-file $DEPIN640 --src-w 1536 --src-h 864 --depth-post-w 1536 --depth-post-h 864 --monitor-hz 1 --json wp0/cand_640x480_2p2_auto_post.json"
run cand_640x480_1p1_split_post "$BIN pool --seg-model $S --depth-model $D640 --seg-ctx 1 --depth-ctx 1 --seg-cores 0 --depth-cores 1 --fps 10 --seconds 10 --window 4 --dup 0 --post both --seg-input-file $SEGIN --depth-input-file $DEPIN640 --src-w 1536 --src-h 864 --depth-post-w 1536 --depth-post-h 864 --monitor-hz 1 --json wp0/cand_640x480_1p1_split_post.json"
run cand_640x480_1p2_auto_post "$BIN pool --seg-model $S --depth-model $D640 --seg-ctx 1 --depth-ctx 2 --seg-cores auto --depth-cores auto,auto --fps 10 --seconds 10 --window 4 --dup 0 --post both --seg-input-file $SEGIN --depth-input-file $DEPIN640 --src-w 1536 --src-h 864 --depth-post-w 1536 --depth-post-h 864 --monitor-hz 1 --json wp0/cand_640x480_1p2_auto_post.json"
run cand_640x480_2p2_auto_nopost "$BIN pool --seg-model $S --depth-model $D640 --seg-ctx 2 --depth-ctx 2 --seg-cores auto,auto --depth-cores auto,auto --fps 10 --seconds 10 --window 4 --dup 0 --post none --seg-input-file $SEGIN --depth-input-file $DEPIN640 --src-w 1536 --src-h 864 --monitor-hz 1 --json wp0/cand_640x480_2p2_auto_nopost.json"
run cand_640x480_1p1_split_nopost "$BIN pool --seg-model $S --depth-model $D640 --seg-ctx 1 --depth-ctx 1 --seg-cores 0 --depth-cores 1 --fps 10 --seconds 10 --window 4 --dup 0 --post none --seg-input-file $SEGIN --depth-input-file $DEPIN640 --src-w 1536 --src-h 864 --monitor-hz 1 --json wp0/cand_640x480_1p1_split_nopost.json"
log "=== candidate 640x480 done ==="
