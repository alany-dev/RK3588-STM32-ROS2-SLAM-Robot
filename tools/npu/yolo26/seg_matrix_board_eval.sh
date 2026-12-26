#!/bin/bash
# Board-side seg-matrix evaluator: runs a model over the 300-image list in chunks,
# taking the shared NPU flock per chunk so other agents can interleave.
# usage: seg_matrix_board_eval.sh MODEL IMGSZ OUT IMAGES LIST [CHUNK] [TOTAL]
set -u
MODEL=$1; IMGSZ=$2; OUT=$3; IMAGES=$4; LIST=$5; CHUNK=${6:-100}; TOTAL=${7:-300}
LOG="${OUT%.json}.log"
mkdir -p "$(dirname "$OUT")" "$(dirname "$LOG")"
echo "start $(date +%FT%T) model=$MODEL imgsz=$IMGSZ chunk=$CHUNK total=$TOTAL" >> "$LOG"
start=0
while [ $start -lt $TOTAL ]; do
  end=$((start+CHUNK)); [ $end -gt $TOTAL ] && end=$TOTAL
  echo "chunk $start-$end wait $(date +%FT%T)" >> "$LOG"
  timeout 1800 flock -w 1800 /tmp/t19_npu.lock -c "python3 /home/cat/work/npu-bench/t19-seg/scripts/seg_matrix_eval_seg_board.py --model '$MODEL' --images '$IMAGES' --list '$LIST' --imgsz $IMGSZ --start $start --end $end --resume --out '$OUT'" >> "$LOG" 2>&1
  rc=$?
  echo "chunk $start-$end done rc=$rc $(date +%FT%T)" >> "$LOG"
  start=$end
done
echo "all done $(date +%FT%T)" >> "$LOG"
