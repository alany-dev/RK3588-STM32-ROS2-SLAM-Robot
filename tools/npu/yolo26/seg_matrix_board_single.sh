#!/bin/bash
# Board-side single-context latency run under the shared NPU lock.
# usage: seg_matrix_board_single.sh MODEL OUT_JSON [RUNS] [CORE]
set -u
MODEL=$1; OUT=$2; RUNS=${3:-120}; CORE=${4:-auto}
mkdir -p "$(dirname "$OUT")"
flock -w 1800 /tmp/t19_npu.lock -c "/home/cat/work/npu-bench/bench_rknn single --model '$MODEL' --core $CORE --runs $RUNS --warmup 10 --json '$OUT'"
