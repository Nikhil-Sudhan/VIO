#!/bin/bash
# Replay a finished native-live run in RViz (whole path, map, events, camera).
# usage: tools/run_replay.sh [session-folder] [replay_to_rviz.py options...]
# Default session = newest folder in data/native-live. Starts only what is not
# already running (roscore) and stops only what it started. Never touches the
# live bridge, the LED watchdog or the live RViz.
set -uo pipefail
source "$(dirname -- "$0")/rviz_env.sh"
cd "$VIO_ROOT"
if [[ $# -gt 0 && "$1" != --* ]]; then SESSION="$1"; shift; else SESSION="$(ls -dt data/native-live/*/ | head -1)"; fi
SESSION="${SESSION%/}"
[[ -f "$SESSION/vio/tracking.csv" ]] || { echo "not a finished run: $SESSION" >&2; exit 1; }
mkdir -p "$ROS_LOG_DIR" "$ROS_HOME"

started=()
cleanup() { for pid in "${started[@]:-}"; do [[ -n "$pid" ]] && kill "$pid" 2>/dev/null; done; }
trap cleanup EXIT INT TERM

master_up() { timeout 4 /usr/bin/python3 -c "import rosgraph; rosgraph.Master('/replay_check').getPid()" >/dev/null 2>&1; }
if ! master_up; then
  roscore -p 11319 >"$ROS_LOG_DIR/replay-roscore.log" 2>&1 &
  started+=($!)
  for _ in $(seq 20); do master_up && break; sleep 0.5; done
fi

LD_PRELOAD="$VIO_ROOT/build/rviz_local_ogre.so" rviz -d "$VIO_ROOT/config/replay.rviz" \
  >"$ROS_LOG_DIR/replay-rviz.log" 2>&1 &
started+=($!)

echo "Replaying $SESSION  (Ctrl-C stops the replay and the RViz window started here)"
/usr/bin/python3 tools/replay_to_rviz.py "$SESSION" "$@"
