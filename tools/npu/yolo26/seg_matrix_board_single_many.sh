#!/bin/bash
# Board-side batch single-context latency runs (core auto, 120 runs) under the shared NPU lock.
# usage: seg_matrix_board_single_many.sh OUT_DIR TAG=MODEL [TAG=MODEL ...]
set -u
OUT_DIR=$1; shift
mkdir -p "$OUT_DIR"
for spec in "$@"; do
  TAG=${spec%%=*}
  MODEL=${spec#*=}
  echo "single $TAG $MODEL $(date +%FT%T)"
  flock -w 1800 /tmp/t19_npu.lock -c "/home/cat/work/npu-bench/bench_rknn single --model '$MODEL' --core auto --runs 120 --warmup 10 --json '$OUT_DIR/single_${TAG}.json'"
done
echo "single_all_done $(date +%FT%T)"
