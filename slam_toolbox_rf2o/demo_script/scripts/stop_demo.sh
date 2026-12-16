#!/usr/bin/env bash
# Stop the stack started by start_demo.sh, start_demo_static.sh,
# start_demo_static_amcl.sh, or start_mapping.sh.
#
# Order:
#   1. AI processes recorded in the demo PID file (if any)
#   2. standalone rf2o + slam_toolbox stop scripts
#   3. Nav2 / chassis driver and EKF / RealSense
#
# Usage:
#   ./stop_demo.sh
#   DRY_RUN=1 ./stop_demo.sh     # only list what would be stopped
#
# If AI was started outside these scripts, use ../stop_ai.sh separately.
set -eo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]:-$0}")" && pwd)"
ROOT_DIR="$(cd -- "$SCRIPT_DIR/.." && pwd)"

# Same defaults as demo_common.sh.
RUN_DIR="${RUN_DIR:-/tmp/demo_script}"
AI_PID_FILE="${AI_PID_FILE:-$RUN_DIR/ai_pids}"
SLAM_DIR="${SLAM_DIR:-/nvt_ros2_example/slam_toolbox}"
RF2O_DIR="${RF2O_DIR:-/nvt_ros2_example/rf2o}"
NAV2_DIR="${NAV2_DIR:-/nvt_ros2_example/nav2}"
EKF_DIR="${EKF_DIR:-/nvt_ros2_example/ekf}"
DEMO_INSTALL="${DEMO_INSTALL:-/nvt_ros2_example/demo_manager/install}"
DRY_RUN="${DRY_RUN:-0}"

log() { echo "[stop_demo] $*"; }

log "stopping demo stack (DRY_RUN=$DRY_RUN)"

# --- 1. AI processes recorded by start_demo* --------------------------------
if [ -s "$AI_PID_FILE" ]; then
  while read -r pid name; do
    [ -n "${pid:-}" ] || continue
    if ! kill -0 "$pid" 2>/dev/null; then
      continue
    fi
    log "stopping $name (pid $pid)"
    if [ "$DRY_RUN" = "1" ]; then
      continue
    fi
    kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
  done < "$AI_PID_FILE"

  if [ "$DRY_RUN" != "1" ]; then
    sleep 2
    while read -r pid name; do
      [ -n "${pid:-}" ] || continue
      if kill -0 "$pid" 2>/dev/null; then
        log "killing $name (pid $pid)"
        kill -KILL -- "-$pid" 2>/dev/null || kill -KILL "$pid" 2>/dev/null || true
      fi
    done < "$AI_PID_FILE"
    rm -f "$AI_PID_FILE"
  fi
else
  log "no AI PID file: $AI_PID_FILE"
fi

# --- 2. demo_manager runtime / rf2o / slam_toolbox / Nav2 / EKF ------------
# The AI PID file above already covers a normal run; stop_demo_only.sh also
# handles a runtime that was started by hand and calls the /demo/stop service.
for spec in \
  "demo_manager:$DEMO_INSTALL/stop_demo_only.sh" \
  "rf2o:$RF2O_DIR/stop.sh" \
  "slam_toolbox:$SLAM_DIR/stop_slam.sh" \
  "nav2:$NAV2_DIR/stop_nav2.sh" \
  "ekf:$EKF_DIR/stop_ekf.sh"; do
  name="${spec%%:*}"
  script="${spec#*:}"
  if [ -x "$script" ]; then
    if [ "$DRY_RUN" = "1" ]; then
      log "would run $script"
    else
      log "running $script"
      "$script" || true
    fi
  else
    log "WARN: $name stop script not found: $script"
  fi
done

log "done"
