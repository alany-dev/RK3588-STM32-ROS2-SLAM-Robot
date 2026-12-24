#!/bin/bash
cd /home/cat/work/npu-bench/t19-av || exit 1
mkdir -p out
SEG=/home/cat/work/npu-bench/models/yolo26n-seg-rk3588.rknn
DEP=/home/cat/work/npu-bench/t19-depth/models/n_depth_640x480_stretch_int8_c32_nyu.rknn
DEPF=/home/cat/work/npu-bench/models/yolo26n-depth-rk3588.rknn
run() {
  local out="$1"; shift
  if [ -f "out/$out" ]; then echo "skip $out (exists)"; return; fi
  echo "start $out $(date +%T)"
  flock -w 1800 /tmp/t19_npu.lock -c "./perception_board_smoke --seconds 3 --adaptive 0 $* --json out/$out" > "out/$out.log" 2>&1
  echo "done $out rc=$? $(date +%T)"
}
run dbgA_rga1.json --seg-model $SEG --depth-model $DEP --depth-input 640x480 --seg-workers 2 --depth-workers 2 --seg-cores auto,auto --depth-cores auto,auto --max-rga 1
run dbgB_fp16_current.json --seg-model $SEG --depth-model $DEPF --seg-workers 2 --depth-workers 2 --seg-cores auto,auto --depth-cores auto,auto
run dbgC_1p1.json --seg-model $SEG --depth-model $DEP --depth-input 640x480 --seg-workers 1 --depth-workers 1 --seg-cores 2 --depth-cores 0 --max-rga 2
run dbgD_rga0.json --seg-model $SEG --depth-model $DEP --depth-input 640x480 --seg-workers 2 --depth-workers 2 --seg-cores auto,auto --depth-cores auto,auto --max-rga 0
echo DEBUG_DONE
