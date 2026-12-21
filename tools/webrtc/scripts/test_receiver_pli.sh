#!/usr/bin/env bash
# libdatachannel receiver PLI->IDR test (ticket 04).
# The receiver asks for a keyframe at --pli-at; the publisher must answer with
# an IDR within a few frames. The publisher runs until its summary JSON exists
# (no fixed sleep guessing how long the receiver takes).
set -u
BIN=${BIN:-/tmp/webrtc-build/webrtc_publisher}
RECV=${RECV:-/tmp/webrtc-build/webrtc_receiver}
WEB=${WEB:-/tmp/webrtc-src/web}
OUT=${OUT:-/tmp/webrtc-results/receiver}
mkdir -p "$OUT"
rm -f "$OUT/r1.json" "$OUT/r1.log" "$OUT/public.summary.json"
pkill -x webrtc_publishe >/dev/null 2>&1
pkill -x webrtc_receiver >/dev/null 2>&1
sleep 0.5
(cd /tmp/webrtc-build && setsid "$BIN" --web-root "$WEB" --results-dir "$OUT" \
  --summary "$OUT/public.summary.json" --seconds 25 --no-adaptive \
  > "$OUT/pub.log" 2>&1 &)
sleep 1.5
"$RECV" --id r1 --seconds 12 --pli-at 4 --json "$OUT/r1.json" \
  > "$OUT/r1.log" 2>&1
cat "$OUT/r1.json"
curl -s http://127.0.0.1:8081/status | head -c 400
echo
for i in $(seq 1 30); do
  [ -s "$OUT/public.summary.json" ] && break
  sleep 1
done
python3 - <<PY
import json
d=json.load(open("$OUT/public.summary.json"))
print("pli", d["pli_received"], "idr", d["idr"])
for v in d["viewers"]:
    print({k: v.get(k) for k in ("id","pli_count","idr_after_pli_ms","keyframes_sent","frames_sent","first_au_key")})
PY
pkill -x webrtc_publishe >/dev/null 2>&1
echo done
