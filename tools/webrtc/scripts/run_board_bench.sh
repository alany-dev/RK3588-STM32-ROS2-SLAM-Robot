#!/usr/bin/env bash
# Board benchmark suite for ticket 04 (MPP + WebRTC + x264 fallback).
# Runs on the RK3588 board; requires:
#   BIN    - webrtc_publisher (libdatachannel 0.24.1 + Rockchip MPP + libx264)
#   WEB    - directory containing viewer.html
#   CHROME - Chromium with H.264 decode support
# Results land as JSON under $OUT.
#
# Chromium needs ~26 s on this board before viewer.html runs, so instead of
# fixed sleeps every scenario waits on observable state: the /status viewer
# list and the viewer result JSON that the page POSTs to /result.
set -u

BIN=${BIN:-/tmp/webrtc-build/webrtc_publisher}
WEB=${WEB:-/tmp/webrtc-src/web}
OUT=${OUT:-/tmp/webrtc-results/t04}
CHROME=${CHROME:-/usr/lib/chromium/chromium}
WS=${WS:-8080}
HTTP=${HTTP:-8081}
BASE="http://127.0.0.1:${HTTP}"

CHROME_FLAGS=(--headless=new --no-sandbox --disable-gpu
  --autoplay-policy=no-user-gesture-required
  --disable-features=WebRtcHideLocalIpsWithMdns
  --allow-loopback-in-peer-connection
  --no-proxy-server --disable-background-networking
  --disable-component-update --disable-sync --no-first-run
  --disable-default-apps --disable-extensions
  --host-resolver-rules="MAP * ~NOTFOUND, EXCLUDE 127.0.0.1")

mkdir -p "$OUT"

log() { echo "[$(date +%H:%M:%S)] $*"; }

kill_all() {
  pkill -f "user-data-dir=/tmp/chrome-" >/dev/null 2>&1
  pkill -x webrtc_publishe >/dev/null 2>&1
  sleep 0.6
}

launch_pub() {
  local name=$1; shift
  (cd /tmp/webrtc-build && setsid "$BIN" --web-root "$WEB" \
      --results-dir "$OUT" --summary "$OUT/$name.summary.json" \
      --ws-port "$WS" --http-port "$HTTP" "$@" \
      > "$OUT/$name.pub.log" 2>&1 &)
  sleep 1.5
}

viewer() {
  local tag=$1 query=$2
  rm -rf "/tmp/chrome-$tag"
  setsid "$CHROME" "${CHROME_FLAGS[@]}" \
    --user-data-dir="/tmp/chrome-$tag" \
    "$BASE/viewer.html?$query" > "$OUT/chrome-$tag.log" 2>&1 &
}

# wait_file <path> <timeout_s>
wait_file() {
  local f=$1 t=${2:-90} i=0
  while [ ! -s "$f" ] && [ "$i" -lt "$t" ]; do sleep 1; i=$((i + 1)); done
  [ -s "$f" ]
}

# wait_status <description> <python-expr over d> [timeout_s]
# The expression sees the /status JSON as d; it must evaluate truthy.
wait_status() {
  local what=$1 expr=$2 t=${3:-90} i=0
  while [ "$i" -lt "$t" ]; do
    if curl -s -m 3 "$BASE/status" 2>/dev/null | python3 -c "
import json,sys
try: d=json.load(sys.stdin)
except Exception: sys.exit(1)
sys.exit(0 if ($expr) else 1)
" 2>/dev/null; then
      log "  ok: $what"
      return 0
    fi
    sleep 1; i=$((i + 1))
  done
  log "  TIMEOUT waiting for $what"
  return 1
}

report() {
  log "results in $OUT:"
  for f in "$OUT"/*.json; do [ -f "$f" ] && log "  $(basename "$f")"; done
}

# ---------------------------------------------------------------------------
# A: four viewers, 5th rejected, PLI -> IDR, one leaves, new viewer -> IDR
#    Chrome page start is ~26 s after launch: a5 is launched alongside a1..a4
#    so it reaches the page while all four slots are still held; a4 only
#    closes later (close_at=30 page-time), after a5 was rejected.
# ---------------------------------------------------------------------------
run_a() {
  log "A: 4 viewers + 5th busy + PLI + disconnect + new viewer"
  kill_all
  launch_pub a_mpp_4viewers --seconds 200 --no-adaptive
  for i in 1 2 3 4; do
    extra="&seconds=110"
    [ "$i" = "2" ] && extra="&seconds=110&pli_at=18"
    [ "$i" = "4" ] && extra="&close_at=30"
    viewer "a$i" "auto=1&name=a_viewer$i&id=a$i&role=secondary$extra"
    sleep 0.4
  done
  viewer "a5" "auto=1&seconds=5&name=a_viewer5_rejected&id=a5&role=secondary"
  wait_file "$OUT/a_viewer5_rejected.json" 90
  curl -s "$BASE/status" > "$OUT/a_status_4viewers.json"
  wait_status "a4 removed after close_at" \
    "not any(v['id']=='a4' for v in d['viewer_list'])" 90 || true
  curl -s "$BASE/status" > "$OUT/a_status_after_close.json"
  viewer "a6" "auto=1&seconds=20&name=a_viewer6_new&id=a6&role=secondary"
  wait_file "$OUT/a_viewer6_new.json" 120
  curl -s "$BASE/status" > "$OUT/a_status_end.json"
  for i in 1 2 3; do wait_file "$OUT/a_viewer$i.json" 120 || true; done
  sleep 3
  kill_all
  report
}

# ---------------------------------------------------------------------------
# B: ICE restart on the live PeerConnection, then full rebuild fallback
# ---------------------------------------------------------------------------
run_b() {
  log "B: ICE restart attempt + full PeerConnection rebuild"
  kill_all
  launch_pub b_ice_restart --seconds 120 --no-adaptive
  viewer "b1" "auto=1&seconds=30&name=b_ice_restart&id=b1&role=primary&ice_restart=1"
  wait_file "$OUT/b_ice_restart.json" 120
  curl -s "$BASE/status" > "$OUT/b_status.json"
  sleep 3
  kill_all
  report
}

# ---------------------------------------------------------------------------
# C: live weak-network ladder cycle from synthetic e2e reports
#    page time 0-30 s bad -> L4, 30-80 s good -> L0, >80 s stale -> L2
# ---------------------------------------------------------------------------
run_c() {
  log "C: live adaptive ladder cycle"
  kill_all
  launch_pub c_adaptive --seconds 200
  viewer "c1" "auto=1&seconds=132&name=c_adaptive_cycle&id=c1&role=primary&inject=cycle&inject_stop_at=115"
  wait_status "ladder reached L4" "d['quality_level'] >= 4" 120 || true
  wait_status "ladder recovered to L0" "d['quality_level'] == 0" 120 || true
  wait_status "no-feedback cap at L2" "d['quality_level'] == 2" 120 || true
  curl -s "$BASE/status" > "$OUT/c_status.json"
  wait_file "$OUT/c_adaptive_cycle.json" 120
  sleep 3
  kill_all
  report
}

# ---------------------------------------------------------------------------
# D: libx264 software fallback through the same WebRTC path
# ---------------------------------------------------------------------------
run_d() {
  log "D: libx264 fallback 640x360@20 1.5 Mbps"
  kill_all
  (cd /tmp/webrtc-build && setsid "$BIN" --web-root "$WEB" \
      --results-dir "$OUT" --summary "$OUT/d_x264.summary.json" \
      --ws-port "$WS" --http-port "$HTTP" --encoder x264 \
      --width 640 --height 360 --fps 20 --bitrate 1500000 --gop 20 \
      --seconds 130 --no-adaptive > "$OUT/d_x264.pub.log" 2>&1 &)
  sleep 1.5
  local pid cpu0 cpu1 hz
  pid=$(pgrep -x webrtc_publishe | head -1)
  cpu0=$(awk '{print $14+$15}' "/proc/$pid/stat" 2>/dev/null || echo 0)
  viewer "d1" "auto=1&seconds=40&name=d_x264_viewer&id=d1&role=primary"
  wait_status "x264 viewer connected" \
    "len([v for v in d['viewer_list'] if v['connected']]) >= 1" 90 || true
  sleep 40
  cpu1=$(awk '{print $14+$15}' "/proc/$pid/stat" 2>/dev/null || echo 0)
  hz=$(getconf CLK_TCK)
  echo "{\"pid\": $pid, \"cpu_ticks_start\": $cpu0, \"cpu_ticks_end\": $cpu1, \"clk_tck\": $hz}" \
    > "$OUT/d_x264_cpu.json"
  curl -s "$BASE/status" > "$OUT/d_status.json"
  wait_file "$OUT/d_x264_viewer.json" 120
  sleep 3
  kill_all
  report
}

case "${1:-all}" in
  a) run_a ;;
  b) run_b ;;
  c) run_c ;;
  d) run_d ;;
  all) run_a; run_b; run_c; run_d ;;
  *) echo "usage: $0 [a|b|c|d|all]"; exit 1 ;;
esac
log "done: $1"
