#!/usr/bin/env bash
# Shared helpers for the demo start scripts (mapping, localization and AMCL).
# This file is sourced; it is not meant to be executed directly.
set -eo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]:-$0}")" && pwd)"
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

LOG_DIR="${LOG_DIR:-/tmp/demo_script}"
RUN_DIR="${RUN_DIR:-/tmp/demo_script}"
AI_PID_FILE="${AI_PID_FILE:-$RUN_DIR/ai_pids}"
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

demo_start_bg() {
  local name="$1"; shift
  local logfile="$LOG_DIR/$name.log"

  if [ "${DRY_RUN:-0}" = "1" ]; then
    demo_log "DRY_RUN: $name: $*"
    return 0
  fi

  setsid "$@" </dev/null >"$logfile" 2>&1 &
  local pid=$!
  echo "$pid $name" >> "$AI_PID_FILE"
  demo_log "$name started pid=$pid log=$logfile"
}

demo_preflight() {
  mkdir -p "$LOG_DIR" "$RUN_DIR"

  [ -f "$NAV2_PARAMS_FILE" ] || demo_die "Nav2 params not found: $NAV2_PARAMS_FILE"
  [ -x "$SLAM_DIR/start_slam.sh" ] || demo_die "missing $SLAM_DIR/start_slam.sh"
  [ -x "$SLAM_DIR/stop_slam.sh" ] || demo_die "missing $SLAM_DIR/stop_slam.sh"
  [ -x "$RF2O_DIR/start.sh" ] || demo_die "missing $RF2O_DIR/start.sh"
  [ -x "$RF2O_DIR/stop.sh" ] || demo_die "missing $RF2O_DIR/stop.sh"
  [ -x "$EKF_DIR/start_ekf.sh" ] || demo_die "missing $EKF_DIR/start_ekf.sh"
  [ -x "$EKF_DIR/stop_ekf.sh" ] || demo_die "missing $EKF_DIR/stop_ekf.sh"
  [ -x "$NAV2_DIR/start_nav2.sh" ] || demo_die "missing $NAV2_DIR/start_nav2.sh"
  [ -x "$NAV2_DIR/stop_nav2.sh" ] || demo_die "missing $NAV2_DIR/stop_nav2.sh"

  if [ "$START_AI" = "1" ]; then
    [ -f "$REALSENSE_WS/local_setup.bash" ] || [ -f "$REALSENSE_WS/setup.bash" ] \
      || demo_die "RealSense workspace not found: $REALSENSE_WS"
    [ -f "$AI_WS/local_setup.bash" ] || [ -f "$AI_WS/setup.bash" ] \
      || demo_die "AI workspace not found: $AI_WS"
    [ -f "$DEMO_WS/install/local_setup.bash" ] \
      || demo_die "Demo workspace not found: $DEMO_WS/install"
    [ -x "$KIT_DIR/tools/start_ai_tf_only.sh" ] \
      || demo_die "missing $KIT_DIR/tools/start_ai_tf_only.sh"
    [ -x "$DEMO_INSTALL/start_demo_only.sh" ] \
      || demo_die "missing $DEMO_INSTALL/start_demo_only.sh"
    [ -x "$DEMO_INSTALL/stop_demo_only.sh" ] \
      || demo_die "missing $DEMO_INSTALL/stop_demo_only.sh"
  fi
}

demo_check_not_running() {
  [ "$START_AI" = "1" ] || return 0

  if [ -s "$AI_PID_FILE" ]; then
    while read -r pid name; do
      [ -n "${pid:-}" ] || continue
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

demo_start_slam() {
  demo_log "[1/4] SLAM (mode=$SLAM_MODE)"
  "$SLAM_DIR/start_slam.sh" "$SLAM_MODE"
  demo_log "[1/4] rf2o"
  "$RF2O_DIR/start.sh"
}

demo_start_ekf() {
  demo_log "[2/4] RealSense + EKF"
  "$EKF_DIR/start_ekf.sh"
}

demo_wait_for_slam() {
  # shellcheck disable=SC1090
  source /opt/ros/jazzy/setup.bash
  demo_log "      waiting for /map, /odometry/filtered and TF map -> base_link ..."
  local ready=0 odom_info map_info tf_out
  for _ in $(seq 1 30); do
    odom_info="$(timeout 8 ros2 topic info /odometry/filtered 2>/dev/null || true)"
    map_info="$(timeout 8 ros2 topic info /map 2>/dev/null || true)"
    tf_out="$(timeout 5 ros2 run tf2_ros tf2_echo map base_link 2>&1 || true)"
    if [[ "$map_info" =~ Publisher\ count:\ [1-9] ]] &&
       [[ "$odom_info" =~ Publisher\ count:\ [1-9] ]] &&
       [[ "$tf_out" == *Translation* ]]; then
      ready=1
      break
    fi
    sleep 2
  done
  [ "$ready" = "1" ] || demo_die "SLAM/EKF not ready after 60 s"
  demo_log "      SLAM/EKF ready"
  # Localization mode loads a posegraph; the 'map' frame can briefly disappear
  # while slam_toolbox finishes.  Give TF listeners (demo_manager) time to fill
  # their buffers before starting Nav2 / AI.
  demo_wait_tf_stable
}

demo_wait_tf_stable() {
  # Require 3 consecutive good map->base_link lookups, 1 s apart.  Non-fatal.
  local need=3 tf_out i
  # shellcheck disable=SC1090
  source /opt/ros/jazzy/setup.bash >/dev/null 2>&1 || return 0
  for i in $(seq 1 30); do
    tf_out="$(timeout 5 ros2 run tf2_ros tf2_echo map base_link 2>&1 || true)"
    if [[ "$tf_out" == *Translation* ]]; then
      need=$((need - 1))
      if [ "$need" -eq 0 ]; then
        demo_log "      TF map->base_link stable"
        return 0
      fi
    else
      need=3
    fi
    sleep 1
  done
  demo_log "WARN (non-fatal): TF map->base_link not stable after 30 s; continuing"
  return 0
}

demo_start_nav2() {
  demo_log "[3/4] Nav2 + chassis driver"
  # The caller already verified the inputs: /map + map->base_link for SLAM,
  # or /scan + odom->base_link for AMCL, plus /odometry/filtered in both modes.
  # Skip start_nav2.sh's duplicate
  # preflight: under load its repeated ROS 2 CLI probes can fail spuriously.
  SKIP_CHECK=1 PARAMS_FILE="$NAV2_PARAMS_FILE" "$NAV2_DIR/start_nav2.sh"
}

demo_source_ai_env() {
  # shellcheck disable=SC1090
  source /opt/ros/jazzy/setup.bash
  demo_source_if_exists "$REALSENSE_WS" || true
  demo_source_if_exists "$DEMO_WS/install" || true
  # AI last, so the vendor package wins over the message-only kit package.
  demo_source_if_exists "$AI_WS" || true
  demo_source_if_exists "$DEMO_INSTALL" || true
}

demo_start_ai() {
  [ "$START_AI" = "1" ] || { demo_log "[4/4] AI disabled (START_AI=0)"; return 0; }

  demo_log "[4/4] AI + person recovery + demo manager"
  demo_source_ai_env

  ros2 pkg prefix ai_human_detection >/dev/null 2>&1 \
    || demo_die "ai_human_detection not found"
  # Retry the CLI, and fall back to checking the installed executable file:
  # a transient empty `ros2 pkg executables` under load must not abort step 4.
  if ! demo_has_executable ai_human_detection ai_human_detection_node; then
    if [ -x "$AI_WS/ai_human_detection/lib/ai_human_detection/ai_human_detection_node" ] || \
       [ -x "/nvt_ros2_example/ai_human_detection/ai_human_detection/lib/ai_human_detection/ai_human_detection_node" ] || \
       [ -x "/root/ros2_ws/install/ai_human_detection/ai_human_detection/lib/ai_human_detection/ai_human_detection_node" ]; then
      demo_log "WARN (non-fatal): ai_human_detection_node not reported by ros2 CLI; file exists, continuing"
    else
      demo_die "ai_human_detection_node not found (check AMENT_PREFIX_PATH; workspace ai_human_detection may shadow the vendor package)"
    fi
  fi
  if ! demo_has_executable demo_manager person_target_recovery_node; then
    # Include the absolute default paths as well, in case DEMO_INSTALL /
    # DEMO_WS were overridden by the caller.
    if [ -x "$DEMO_INSTALL/demo_manager/lib/demo_manager/person_target_recovery_node" ] || \
       [ -x "/nvt_ros2_example/demo_manager/install/demo_manager/lib/demo_manager/person_target_recovery_node" ] || \
       [ -x "$DEMO_WS/install/demo_manager/demo_manager/lib/demo_manager/person_target_recovery_node" ] || \
       [ -x "/root/ros2_ws/install/demo_manager/demo_manager/lib/demo_manager/person_target_recovery_node" ]; then
      demo_log "WARN (non-fatal): person_target_recovery_node not reported by ros2 CLI; file exists, continuing"
    else
      demo_log "DEBUG demo_manager: DEMO_INSTALL=$DEMO_INSTALL DEMO_WS=$DEMO_WS"
      demo_log "DEBUG prefix=$(ros2 pkg prefix demo_manager 2>&1 || true)"
      demo_die "person_target_recovery_node not found in demo_manager"
    fi
  fi
  demo_prefix="$(ros2 pkg prefix demo_manager 2>/dev/null || true)"
  case "$demo_prefix" in
    "$DEMO_INSTALL"/*) ;;
    *) demo_die "demo_manager resolves to '${demo_prefix:-<none>}', expected under $DEMO_INSTALL" ;;
  esac

  if [ "$START_REALSENSE" = "1" ] && ! pgrep -f '[r]ealsense2_camera_node' >/dev/null 2>&1; then
    demo_die "START_REALSENSE=1 but no camera is running; start EKF first"
  fi

  if [ ! -e /dev/nvt_gfx0 ]; then
    demo_log "loading nvt_gfx kernel module"
    modprobe nvt_gfx 2>/dev/null || demo_log "WARN: modprobe nvt_gfx failed"
  fi

  demo_start_bg ai_node ros2 run ai_human_detection ai_human_detection_node
  demo_wait_topic /person_infos "$TOPIC_WAIT" "AI node" || true

  demo_start_bg ai_tf "$KIT_DIR/tools/start_ai_tf_only.sh" \
    camera_x:="$CAMERA_X" camera_y:="$CAMERA_Y" camera_z:="$CAMERA_Z"

  # v1.1.0 launcher: person_target_recovery_node first, then
  # demo_manager_node; it exits when either of them dies.
  demo_start_bg demo_runtime "$DEMO_INSTALL/start_demo_only.sh"
  demo_wait_topic /person_infos_stable "$TOPIC_WAIT" "person target recovery" || true
  demo_wait_topic /demo/person_markers "$DEMO_READY_WAIT" "demo manager" || \
    demo_log "WARN (non-fatal): /demo/person_markers not seen after ${DEMO_READY_WAIT}s; startup continues"
}

demo_print_done() {
  echo
  demo_log "started"
  echo "   domain : $ROS_DOMAIN_ID"
  echo "   nav2   : $NAV2_PARAMS_FILE"
  echo "   logs   : $LOG_DIR"
  echo "   stop   : $SCRIPT_DIR/stop_demo.sh"
}
