#!/bin/bash
set -euo pipefail
source "$(dirname -- "$0")/rviz_env.sh"
cd "$VIO_ROOT"
# Live runs tolerate up to 2 s without visual corrections before declaring loss (default 1 s).
export VIO_MAX_VISUAL_GAP_S="${VIO_MAX_VISUAL_GAP_S:-2.0}"
# Allow up to 4 s of sliding to establish depth (default 2 s).
export VIO_MAX_DEPTH_MOTION_S="${VIO_MAX_DEPTH_MOTION_S:-4.0}"
exec /usr/bin/python3 tools/native_demo.py "$@"
