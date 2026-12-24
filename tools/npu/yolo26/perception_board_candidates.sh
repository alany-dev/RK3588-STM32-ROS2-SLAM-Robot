#!/bin/bash
# Ticket 19 candidate smoke runs for the AV PerceptionStage (real RKNN/RGA).
# Each run takes the shared NPU lock separately so other agents are not starved.
cd /home/cat/work/npu-bench/t19-av || exit 1
mkdir -p out
SEG=/home/cat/work/npu-bench/t19-seg/models
DEP=/home/cat/work/npu-bench/t19-depth/models
run() {
  local out="$1"; shift
  if [ -f "out/$out" ]; then echo "skip $out (exists)"; return; fi
  echo "start $out $(date +%T)"
  flock -w 1800 /tmp/t19_npu.lock -c "./perception_board_smoke --seconds 6 --adaptive 0 $* --json out/$out" > "out/$out.log" 2>&1
  echo "done $out rc=$? $(date +%T)"
}
run cand1_640int8_768int8_2p2.json --seg-model $SEG/yolo26n-seg-640-coco128-128-int8.rknn --depth-model $DEP/n_depth_768_stretch_int8_c32_nyu.rknn --seg-workers 2 --depth-workers 2 --seg-cores auto,auto --depth-cores auto,auto
run cand7_640int8_640x480int8_2p2.json --seg-model $SEG/yolo26n-seg-640-coco128-128-int8.rknn --depth-model $DEP/n_depth_640x480_stretch_int8_c32_nyu.rknn --depth-input 640x480 --seg-workers 2 --depth-workers 2 --seg-cores auto,auto --depth-cores auto,auto
run cand8_640int8_640x480int8_1p1.json --seg-model $SEG/yolo26n-seg-640-coco128-128-int8.rknn --depth-model $DEP/n_depth_640x480_stretch_int8_c32_nyu.rknn --depth-input 640x480 --seg-workers 1 --depth-workers 1 --seg-cores 2 --depth-cores 0
run cand9_640int8_640x480int8_1p2.json --seg-model $SEG/yolo26n-seg-640-coco128-128-int8.rknn --depth-model $DEP/n_depth_640x480_stretch_int8_c32_nyu.rknn --depth-input 640x480 --seg-workers 1 --depth-workers 2 --seg-cores 2 --depth-cores 0,1
run cand10_512int8_640x480int8_2p2.json --seg-model $SEG/yolo26n-seg-512-coco128-128-int8.rknn --seg-input 512x512 --depth-model $DEP/n_depth_640x480_stretch_int8_c32_nyu.rknn --depth-input 640x480 --seg-workers 2 --depth-workers 2 --seg-cores auto,auto --depth-cores auto,auto
run cand2_640int8_736x416int8_2p2.json --seg-model $SEG/yolo26n-seg-640-coco128-128-int8.rknn --depth-model $DEP/n_depth_736x416_stretch_int8_c32_nyu.rknn --depth-input 736x416 --seg-workers 2 --depth-workers 2 --seg-cores auto,auto --depth-cores auto,auto
run cand3_640int8_736x416int8_1p1.json --seg-model $SEG/yolo26n-seg-640-coco128-128-int8.rknn --depth-model $DEP/n_depth_736x416_stretch_int8_c32_nyu.rknn --depth-input 736x416 --seg-workers 1 --depth-workers 1 --seg-cores 2 --depth-cores 0
run cand6_640int8_768int8_1p1.json --seg-model $SEG/yolo26n-seg-640-coco128-128-int8.rknn --depth-model $DEP/n_depth_768_stretch_int8_c32_nyu.rknn --seg-workers 1 --depth-workers 1 --seg-cores 2 --depth-cores 0
echo ALL_DONE
