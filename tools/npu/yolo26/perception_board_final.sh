#!/bin/bash
cd /home/cat/work/npu-bench/t19-av || exit 1
mkdir -p out
SEG=/home/cat/work/npu-bench/models/yolo26n-seg-rk3588.rknn
DEP640=/home/cat/work/npu-bench/t19-depth/models/n_depth_640x480_stretch_int8_c32_nyu.rknn
DEP768=/home/cat/work/npu-bench/t19-depth/models/n_depth_768_stretch_int8_c32_nyu.rknn
DEPF=/home/cat/work/npu-bench/models/yolo26n-depth-rk3588.rknn
run() {
  local out="$1"; shift
  if [ -f "out/$out" ]; then echo "skip $out (exists)"; return; fi
  echo "start $out $(date +%T)"
  flock -w 1800 /tmp/t19_npu.lock -c "./perception_board_smoke --seconds 6 --adaptive 0 $* --json out/$out" > "out/$out.log" 2>&1
  echo "done $out rc=$? $(date +%T)"
}
run final_sfp16_640x480int8_2p2.json --seg-model $SEG --depth-model $DEP640 --depth-input 640x480 --seg-workers 2 --depth-workers 2 --seg-cores auto,auto --depth-cores auto,auto
run final_sfp16_640x480int8_1p1.json --seg-model $SEG --depth-model $DEP640 --depth-input 640x480 --seg-workers 1 --depth-workers 1 --seg-cores 2 --depth-cores 0
run final_sfp16_640x480int8_1p2.json --seg-model $SEG --depth-model $DEP640 --depth-input 640x480 --seg-workers 1 --depth-workers 2 --seg-cores 2 --depth-cores 0,1
run final_sfp16_640x480int8_2p2_rga1.json --seg-model $SEG --depth-model $DEP640 --depth-input 640x480 --seg-workers 2 --depth-workers 2 --seg-cores auto,auto --depth-cores auto,auto --max-rga 1
run final_sfp16_768int8_2p2.json --seg-model $SEG --depth-model $DEP768 --seg-workers 2 --depth-workers 2 --seg-cores auto,auto --depth-cores auto,auto
run final_sfp16_768fp16_2p2.json --seg-model $SEG --depth-model $DEPF --seg-workers 2 --depth-workers 2 --seg-cores auto,auto --depth-cores auto,auto
echo FINAL_DONE
