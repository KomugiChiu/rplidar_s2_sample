#!/usr/bin/env bash
# Shared helpers for the demo start scripts (mapping, localization and AMCL).
# This file is sourced; it is not meant to be executed directly.
set -eo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]:-$0}")/.." && pwd)"
ROOT_DIR="$(cd -- "$SCRIPT_DIR/.." && pwd)"

SLAM_DIR="${SLAM_DIR:-/nvt_ros2_example/slam_toolbox}"
RF2O_DIR="${RF2O_DIR:-/nvt_ros2_example/rf2o}"
NAV2_DIR="${NAV2_DIR:-/nvt_ros2_example/nav2}"
EKF_DIR="${EKF_DIR:-/nvt_ros2_example/ekf}"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-99}"

NAV2_PARAMS_FILE="${NAV2_PARAMS_FILE:-$NAV2_DIR/nav2_params_plugin.yaml}"
export USE_LOCALIZATION=0
START_AI="${START_AI:-1}"
START_REALSENSE="${START_REALSENSE:-0}"
CAMERA_X="${CAMERA_X:-0.0}"
CAMERA_Y="${CAMERA_Y:-0.0}"
CAMERA_Z="${CAMERA_Z:-0.0}"

source "$SCRIPT_DIR/lib/paths.sh"
TOPIC_WAIT="${TOPIC_WAIT:-20}"
# localization mode loads a posegraph, so demo_manager needs longer to publish
# /demo/person_markers.  A timeout is only a warning, never fatal.
DEMO_READY_WAIT="${DEMO_READY_WAIT:-40}"

REALSENSE_WS="${REALSENSE_WS:-/nvt_ros2_example/realsense-ros}"
AI_WS="${AI_WS:-/nvt_ros2_example/ai_human_detection}"
DEMO_WS="${DEMO_WS:-$HOME/ros2_ws}"
KIT_DIR="${KIT_DIR:-/nvt_ros2_example/demo_manager/fixed_build}"
# demo_manager runtime v1.1.0 ships BOTH demo_manager_node and
# person_target_recovery_node, and start_demo_only.sh launches the pair.
# There is no separate person_target_recovery prefix any more.
DEMO_INSTALL="${DEMO_INSTALL:-/nvt_ros2_example/demo_manager/install}"

demo_log()  { echo "[demo] $*"; }
demo_die()  { echo "[demo] ERROR: $*" >&2; exit 1; }

demo_source_if_exists() {
  local path="$1"
  if [ -f "$path/local_setup.bash" ]; then
    # shellcheck disable=SC1090
    source "$path/local_setup.bash" >/dev/null 2>&1 || true
    return 0
  fi
  if [ -f "$path/setup.bash" ]; then
    # shellcheck disable=SC1090
    source "$path/setup.bash" >/dev/null 2>&1 || true
    return 0
  fi
  return 1
}

demo_topic_seen() {
  # Do not use `ros2 topic list | grep -q`: grep -q exits on the first match,
  # which can SIGPIPE ros2 and, under `set -o pipefail`, turn a successful
  # match into a non-zero status (false "topic not seen").
  local wanted="$1" line list
  list="$(timeout 5 ros2 topic list 2>/dev/null || true)"
  while IFS= read -r line; do
    [ "$line" = "$wanted" ] && return 0
  done <<< "$list"
  return 1
}

# Retry the ROS 2 CLI: under load it can transiently return empty output.
demo_has_executable() {
  local pkg="$1" needle="$2" out i
  for i in 1 2 3 4 5; do
    out="$(timeout 10 ros2 pkg executables "$pkg" 2>/dev/null || true)"
    case "$out" in
      *"$needle"*) return 0 ;;
    esac
    sleep 1
  done
  return 1
}

demo_wait_topic() {
  local topic="$1" timeout_s="$2" name="$3" i
  for i in $(seq 1 "$timeout_s"); do
    if demo_topic_seen "$topic"; then
      demo_log "$name ready: $topic"
      return 0
    fi
    sleep 1
  done
  demo_log "WARN (non-fatal): $name topic not seen after ${timeout_s}s: $topic"
  return 1
}

source "$SCRIPT_DIR/lib/process.sh"

demo_check_not_running() {
  [[ ${DRY_RUN:-0} != 1 ]] || return 0
  [ "$START_AI" = "1" ] || return 0

  if [ -s "$AI_PID_FILE" ]; then
    while read -r pid name; do
      [[ "$pid" =~ ^[1-9][0-9]+$ ]] || continue
      if kill -0 "$pid" 2>/dev/null; then
        demo_die "$name is already running (pid $pid); stop the demo first"
      fi
    done < "$AI_PID_FILE"
    rm -f "$AI_PID_FILE"
  fi
  if pgrep -f '[a]i_human_detection_node' >/dev/null 2>&1; then
    demo_die "ai_human_detection_node is already running; stop the demo first"
  fi
  if pgrep -f '[p]erson_target_recovery_node|[d]emo_manager_node' >/dev/null 2>&1; then
    demo_die "person_target_recovery_node/demo_manager_node already running; stop the demo first"
  fi
  : > "$AI_PID_FILE"
}

demo_validate_posegraph() {
  local map_file
  map_file="$(sed -n 's/^[[:space:]]*map_file_name:[[:space:]]*"\{0,1\}\([^"]*\)"\{0,1\}[[:space:]]*$/\1/p' \
    "$SLAM_PARAMS" | head -n1)"
  [ -n "$map_file" ] || demo_die "no map_file_name in $SLAM_PARAMS"
  [ -f "${map_file}.posegraph" ] && [ -f "${map_file}.data" ] \
    || demo_die "posegraph not found: ${map_file}.posegraph / .data"
  if ! grep -qE '^[[:space:]]*(map_start_pose|map_start_at_dock):' "$SLAM_PARAMS"; then
    demo_log "WARN: neither map_start_pose nor map_start_at_dock is set in $SLAM_PARAMS"
  fi
}

source "$SCRIPT_DIR/lib/navigation.sh"

source "$SCRIPT_DIR/lib/ai.sh"

demo_print_done() {
  echo
  demo_log "started"
  echo "   domain : $ROS_DOMAIN_ID"
  echo "   nav2   : $NAV2_PARAMS_FILE"
  echo "   logs   : $LOG_DIR"
  echo "   stop   : $SCRIPT_DIR/stop_demo.sh"
}
