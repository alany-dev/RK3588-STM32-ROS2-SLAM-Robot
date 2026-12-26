#!/bin/bash
# Board-side RSS delta runs for seg-matrix models under the shared NPU lock.
# usage: seg_matrix_board_rss.sh IMGSZ OUT_DIR MODEL [MODEL ...]
set -u
IMGSZ=$1; OUT_DIR=$2; shift 2
mkdir -p "$OUT_DIR"
for MODEL in "$@"; do
  BASE=$(basename "$MODEL" .rknn)
  echo "rss $MODEL -> $OUT_DIR/rss_${BASE}.json $(date +%FT%T)"
  flock -w 1800 /tmp/t19_npu.lock -c "python3 /home/cat/work/npu-bench/t19-seg/scripts/seg_matrix_rss.py --model '$MODEL' --imgsz $IMGSZ --runs 50 --out '$OUT_DIR/rss_${BASE}.json'"
done
