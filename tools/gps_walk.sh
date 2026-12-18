#!/bin/bash
# Outdoor hand-held VIO walk with the FC's GPS as reference.
#
#   tools/gps_walk.sh start [--indoor] [--seconds N]   start recording (detached; survives SSH loss)
#   tools/gps_walk.sh status                           live tracking / GPS / FC link summary
#   tools/gps_walk.sh stop                             finish normally, save, stop the FC bridge
#
# Records into data/gps-walk/<time>/:
#   recorder/<session>/  camera frames (all), IMU, lidar, live VIO output (vio/), session.json
#   fc/                  FC MAVLink tlog + Pi-clock-stamped messages (GPS, attitude, EKF, IMU), sent VIO
# The FC also writes its own SD log (LOG_DISARMED=1).
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "$0")/.." && pwd)"
cd "$ROOT"
WALKS="$ROOT/data/gps-walk"
CURRENT="$WALKS/current"
PY=/home/pluto/vio-env/bin/python
BENCH_PY="$ROOT/bench-env/bin/python"

alive() { [ -n "${1:-}" ] && kill -0 "$1" 2>/dev/null; }

cmd="${1:-status}"; shift || true
case "$cmd" in
start)
  indoor=0; seconds=1800
  while [ $# -gt 0 ]; do
    case "$1" in
      --indoor) indoor=1;;
      --seconds) seconds="$2"; shift;;
      *) echo "unknown option $1" >&2; exit 2;;
    esac; shift
  done
  if [ -e "$CURRENT/recorder.pid" ] && alive "$(cat "$CURRENT/recorder.pid")"; then
    echo "A walk is already recording: $(readlink -f "$CURRENT")" >&2; exit 1
  fi
  if pgrep -f "tools/record.py" >/dev/null; then echo "record.py already running (another demo?)" >&2; exit 1; fi
  if [ "$indoor" = 1 ]; then
    CAL="$ROOT/calibration/downward-case-20261204/supervised-downward-v2/estimator_config.yaml"
    CAM="$ROOT/config/camera-candidate.json"
  else
    CAL="$ROOT/calibration/downward-case-20261204/supervised-downward-v2-outdoor/estimator_config.yaml"
    CAM="$ROOT/config/camera-outdoor.json"
  fi
  suffix=""; [ "$indoor" = 1 ] && suffix="_indoor"
  WALK="$WALKS/$(date +%Y%m%d_%H%M%S)$suffix"
  mkdir -p "$WALK/recorder"
  ln -sfn "$WALK" "$CURRENT"
  # VIO IMU -> FC body rotation (tools/mount_check.py measures it). Flight drone 2026-12-18:
  # user says the module arrow = FC arrow -> aligned.
  VIO_MOUNT="${VIO_MOUNT:-aligned}"
  # Same estimator tolerances as the native demo (tools/start_native_demo.sh).
  export VIO_MAX_VISUAL_GAP_S="${VIO_MAX_VISUAL_GAP_S:-2.0}" VIO_MAX_DEPTH_MOTION_S="${VIO_MAX_DEPTH_MOTION_S:-4.0}"
  export VIO_NATIVE_DISPLAY=1   # display.json + tracks.jpg for the LED watchdog and status
  cat > "$WALK/walk.json" <<EOF
{"started_local": "$(date -Iseconds)", "started_boot_ns": $(python3 -c 'import time;print(time.clock_gettime_ns(time.CLOCK_BOOTTIME))'),
 "estimator_config": "$CAL", "camera_config": "$CAM", "seconds_limit": $seconds,
 "VIO_MAX_VISUAL_GAP_S": "$VIO_MAX_VISUAL_GAP_S", "VIO_MAX_DEPTH_MOTION_S": "$VIO_MAX_DEPTH_MOTION_S", "mount": "$VIO_MOUNT",
 "git_head": "$(git rev-parse HEAD)", "git_dirty": $([ -n "$(git status --porcelain -- tools adapter config calibration)" ] && echo true || echo false)}
EOF
  # FC bridge first: it logs GPS from before the first camera frame.
  setsid nohup "$BENCH_PY" -u tools/fc_bridge.py --walk "$WALK" --mount "$VIO_MOUNT" >"$WALK/fc_bridge.log" 2>&1 < /dev/null &
  echo $! > "$WALK/bridge.pid"
  # Project-local native libraries for vio_stream (as tools/start_native_demo.sh via rviz_env.sh).
  set +u; source "$ROOT/tools/env.sh"; set -u
  setsid nohup "$PY" -u tools/record.py --seconds "$seconds" --finish-on-usr1 \
      --experimental-calibration --estimator-config "$CAL" --config "$CAM" \
      --ram-estimator-output --save-camera-every "${SAVE_CAMERA_EVERY:-4}" --image-format pgm --temperature --image-queue-frames 1600 \
      --range-finder /dev/ttyAMA0 --range-config "$ROOT/config/rangefinder-tfmini-s.yaml" \
      --output "$WALK/recorder" >"$WALK/recorder.log" 2>&1 < /dev/null &
  echo $! > "$WALK/recorder.pid"
  # LED watchdog once the session folder exists. set +e/pipefail: this script's -e/pipefail
  # made the first `ls` (folder not there yet) kill the subshell, so the LED never started.
  ( set +e +o pipefail
    for _ in $(seq 60); do
      s=$(ls -d "$WALK"/recorder/*/ 2>/dev/null | head -1)
      if [ -n "$s" ]; then exec setsid /usr/bin/python3 tools/led_watchdog.py --session "$s" >"$WALK/led.log" 2>&1 < /dev/null; fi
      sleep 1
    done ) &
  echo $! > "$WALK/led.pid"
  echo "Recording: $WALK"
  echo "Keep the drone still ~2 s (rest), then walk. 'tools/gps_walk.sh stop' to finish (auto-stops after ${seconds}s)."
  ;;
status)
  [ -e "$CURRENT" ] || { echo "no walk yet"; exit 0; }
  WALK="$(readlink -f "$CURRENT")"
  rp=$(cat "$WALK/recorder.pid" 2>/dev/null || true); bp=$(cat "$WALK/bridge.pid" 2>/dev/null || true)
  echo "walk: $WALK"
  echo "recorder: $(alive "$rp" && echo running || echo stopped)   fc_bridge: $(alive "$bp" && echo running || echo stopped)"
  python3 - "$WALK" <<'EOF'
import json,sys,glob,os,time
w=sys.argv[1]
s=glob.glob(w+'/recorder/*/session.json')
if s:
    d=json.load(open(s[0])); print(f"session: {d.get('status')}  frames {d.get('frames_written')}/{d.get('frames_enqueued')}  image queue max {d.get('image_queue_high_water')}/{d.get('image_queue_capacity')}")
    t=os.path.join(os.path.dirname(s[0]),'vio','tracking.csv')
    if os.path.exists(t):
        rows=open(t).read().strip().split('\n')[1:]
        if rows:
            last=rows[-1].split(','); valid=sum(r.split(',')[3]=='1' for r in rows)
            print(f"vio: t={float(last[0]):.0f}s state={last[2]} epoch={last[1]} valid {100*valid/len(rows):.0f}% of {len(rows)} frames  reason={last[8]}")
f=w+'/fc/status.json'
if os.path.exists(f):
    b=json.load(open(f))
    print(f"fc: gps fix={b['gps_fix_type']} sats={b['gps_sats']} hacc={b['gps_hacc_m']}m  odometry sent={b['odometry_sent']} (age {b['last_odometry_age_s']}s)  range sent={b['range_sent']}  armed={b['fc_armed']}")
    pa=b.get('prearm',{})
    recent=[k for k,v in pa.items() if v>=max(pa.values())-3e9] if pa else []
    print('fc prearm (latest check):', ' | '.join(recent) if recent else 'none reported')
    if b['last_statustext']: print('fc text:', ' | '.join(b['last_statustext'][-3:]))
EOF
  df -h "$WALKS" | tail -1 | awk '{print "disk free: "$4}'
  ;;
stop)
  WALK="$(readlink -f "$CURRENT")"
  rp=$(cat "$WALK/recorder.pid"); bp=$(cat "$WALK/bridge.pid")
  if alive "$rp"; then
    kill -USR1 "$rp"; echo "Finishing recorder (saving estimator output)..."
    for _ in $(seq 120); do alive "$rp" || break; sleep 1; done
    alive "$rp" && echo "recorder still running after 120 s; check $WALK/recorder.log" >&2
  fi
  sleep 3   # FC log tail after the last pose
  alive "$bp" && kill -TERM "$bp"
  for _ in $(seq 10); do alive "$bp" || break; sleep 1; done
  lp=$(cat "$WALK/led.pid" 2>/dev/null || true)
  pkill -TERM -f "led_watchdog.py --session $WALK" 2>/dev/null || true
  alive "$lp" && kill -TERM "$lp" 2>/dev/null || true
  "$0" status
  ;;
*) echo "usage: $0 start [--indoor] [--seconds N] | status | stop" >&2; exit 2;;
esac
