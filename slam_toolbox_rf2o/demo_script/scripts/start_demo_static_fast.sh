#!/usr/bin/env bash
# Fixed YAML map + AMCL. Launch every process before probing topics or TF.
# MAP_FILE=/path/map.yaml READY_TIMEOUT=60 ./start_demo_static_fast.sh
# DRY_RUN=1 prints commands without starting processes or checking ROS topics.
# Stop with ./stop_demo.sh. Does not call /demo/start or send motion commands.
set -eo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
  sed -n '2,5p' "$0" | sed 's/^# //'
  exit 0
fi
NAV2_PARAMS_FILE="${NAV2_PARAMS_FILE:-${NAV2_DIR:-/nvt_ros2_example/nav2}/nav2_params_amcl.yaml}"
source "$SCRIPT_DIR/demo_common.sh"
export MAP_FILE="${MAP_FILE:-/nvt_ros2_example/maps/slam_map_latest.yaml}"
export NAV2_PARAMS_FILE
export READY_TIMEOUT="${READY_TIMEOUT:-60}"
export START_AI
DRY_RUN="${DRY_RUN:-0}"
RPLIDAR_WS="${RPLIDAR_WS:-$SLAM_DIR/../rplidar_ros}"
REALSENSE_SETUP="${REALSENSE_SETUP:-/opt/ros/jazzy/setup.bash}"
EKF_PARAMS_FILE="${EKF_PARAMS_FILE:-$EKF_DIR/ekf_params.yaml}"
RF2O_PARAMS="${RF2O_PARAMS:-$RF2O_DIR/rf2o_params.yaml}"
ROBOT_WS="${ROBOT_WS:-/root/raspybot/yahboomcar_ws}"
LIBRARY_WS="${LIBRARY_WS:-/root/raspybot/library_ws/py_install}"
PLUGIN_WS="${PLUGIN_WS:-/root/nav2_deadband_ws}"
SERIAL_PORT="${SERIAL_PORT:-/dev/ttyUSB0}"
KEEPOUT="${KEEPOUT:-1}"
KEEPOUT_MASK="${KEEPOUT_MASK:-$NAV2_DIR/maps/keepout_mask.yaml}"

# Files/process ownership are checked before launching. No DDS probes here.
python3 - "$MAP_FILE" "$READY_TIMEOUT" <<'PY'
import math, pathlib, sys, yaml
try:
    path = pathlib.Path(sys.argv[1])
    config = yaml.safe_load(path.read_text())
    image = pathlib.Path(config['image'])
    if not image.is_absolute():
        image = path.parent / image
    if not image.is_file():
        raise ValueError(f'map image not found: {image}')
    seconds = float(sys.argv[2])
    if not math.isfinite(seconds) or seconds <= 0:
        raise ValueError('READY_TIMEOUT must be positive and finite')
except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as exc:
    sys.exit(f'[fast_demo] ERROR: {exc}')
PY
for file in "$NAV2_PARAMS_FILE" "$EKF_PARAMS_FILE" "$RF2O_PARAMS" \
            "$NAV2_DIR/bringup_bond_launch.py" "$SCRIPT_DIR/check_demo_ready.py"; do
  [[ -f "$file" ]] || demo_die "missing file: $file"
done
if [[ "$DRY_RUN" != 1 ]]; then
  [[ -f "$REALSENSE_SETUP" ]] || demo_die "RealSense setup missing: $REALSENSE_SETUP"
fi
if [[ "$KEEPOUT" == 1 ]]; then
  [[ -f "$NAV2_DIR/keepout_filter_launch.py" ]] || demo_die "missing keepout_filter_launch.py"
fi
if [[ "$START_AI" == 1 ]]; then
  DEMO_CONFIG="${DEMO_CONFIG:-$DEMO_INSTALL/demo_manager/share/demo_manager/config}"
  for file in "$DEMO_CONFIG/demo_manager.yaml" "$DEMO_CONFIG/person_target_recovery.yaml"; do
    [[ -f "$file" ]] || demo_die "missing file: $file"
  done
fi

if [[ "$DRY_RUN" != 1 ]]; then
  [[ -e "$SERIAL_PORT" ]] || demo_die "no LiDAR serial port: $SERIAL_PORT"
  if [[ -s "$AI_PID_FILE" ]]; then
    while read -r pid name; do
      if kill -0 "$pid" 2>/dev/null; then
        demo_die "$name is already running (pid $pid); run $SCRIPT_DIR/stop_demo.sh first"
      fi
    done < "$AI_PID_FILE"
  fi
  if pgrep -f '[r]plidar_ros/rplidar_node|[r]f2o_laser_odometry_node|[r]ealsense2_camera_node|[r]obot_localization/ekf_node|[n]av2_amcl/amcl|[n]av2_controller/controller_server|[M]cnamu_driver|[a]i_human_detection_node|[p]erson_target_recovery_node|[d]emo_manager_node|[s]lam_toolbox/.*node' >/dev/null; then
    demo_die "a demo component is already running; stop the old stack first"
  fi
  if [[ -n "${FAST_DESKEW_NODE:-}" ]] && pgrep -f '[/]scan_deskew_node( |$)' >/dev/null; then
    demo_die "scan_deskew_node already running"
  fi
  source /opt/ros/jazzy/setup.bash
  for prefix in "$RPLIDAR_WS" "$RF2O_DIR"; do
    demo_source_if_exists "$prefix" || demo_die "workspace missing: $prefix"
  done
  for prefix in "$PLUGIN_WS/install" "$ROBOT_WS/install"; do
    demo_source_if_exists "$prefix" || true
  done
  if [[ "$START_AI" == 1 ]]; then
    demo_source_ai_env
    demo_prefix="$(ros2 pkg prefix demo_manager)"
    [[ "$demo_prefix" == "$DEMO_INSTALL/"* ]] || demo_die "demo_manager resolves outside $DEMO_INSTALL: $demo_prefix"
    [[ -e /dev/nvt_gfx0 ]] || modprobe nvt_gfx || demo_die "cannot load nvt_gfx"
  fi
  export PYTHONPATH="$LIBRARY_WS:${PYTHONPATH:-}"
  export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
  unset ROS_LOCALHOST_ONLY
  mkdir -p "$LOG_DIR" "$(dirname -- "$AI_PID_FILE")"
  : > "$AI_PID_FILE"
fi

fast_start() {
  local name="$1"; shift
  if [[ "$DRY_RUN" == 1 ]]; then
    printf '[fast_demo] launch %s:' "$name"
    printf ' %q' "$@"
    printf '\n'
    return
  fi
  demo_start_bg "$name" "$@"
}

if [[ "$KEEPOUT" == 1 && ! -f "$KEEPOUT_MASK" && "$DRY_RUN" != 1 ]]; then
  mkdir -p "$(dirname -- "$KEEPOUT_MASK")"
  printf 'P5\n1 1\n255\n\xfe' > "${KEEPOUT_MASK%.yaml}.pgm"
  printf 'image: %s\nmode: trinary\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n' \
    "$(basename -- "${KEEPOUT_MASK%.yaml}.pgm")" > "$KEEPOUT_MASK"
fi

SECONDS=0
demo_log "fast static map + AMCL; domain=$ROS_DOMAIN_ID map=$MAP_FILE"
# Intentionally bypass start_slam/start.sh/start_ekf/start_nav2 readiness gates
# and fixed sleeps. RF2O must include patches/rf2o_laser_tf_retry.patch.
fast_start tf_base ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z "${BASE_LINK_Z:-0.10}" --qx 0 --qy 0 --qz 0 --qw 1 \
  --frame-id base_footprint --child-frame-id base_link
fast_start tf_laser ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z "${LASER_REL_Z:-0.10}" --roll 0 --pitch 0 --yaw "${LASER_YAW:-3.141592653589793}" \
  --frame-id base_link --child-frame-id laser
fast_start rplidar ros2 launch rplidar_ros rplidar_s2_launch.py \
  serial_port:="$SERIAL_PORT" serial_baudrate:=1000000 frame_id:=laser \
  angle_compensate:=true scan_mode:="${SCAN_MODE:-DenseBoost}"
ready_args=()
if [[ -n "${FAST_DESKEW_NODE:-}" ]]; then
  fast_start scan_deskew "$FAST_DESKEW_NODE" --ros-args --params-file "$DESKEW_PARAMS"
  ready_args+=(--deskew)
fi
fast_start rf2o ros2 run rf2o_laser_odometry rf2o_laser_odometry_node --ros-args --params-file "$RF2O_PARAMS"
# Isolate camera runtime from the AI/vendor overlays: their camera build can
# require a different librealsense ABI than the system runtime.
fast_start realsense env -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH -u COLCON_PREFIX_PATH \
  -u LD_LIBRARY_PATH -u PYTHONPATH bash -c 'set -e; source "$1"; shift; exec "$@"' \
  bash "$REALSENSE_SETUP" ros2 launch realsense2_camera rs_launch.py \
  enable_gyro:=true enable_accel:=true enable_rgbd:=true enable_sync:=true \
  align_depth.enable:=true enable_color:=true enable_depth:=true \
  enable_infra1:=false enable_infra2:=false \
  rgb_camera.color_profile:=640x480x15 depth_module.depth_profile:=640x480x15
fast_start tf_camera ros2 run tf2_ros static_transform_publisher \
  --x "${CAM_X:-0.08}" --y "${CAM_Y:-0}" --z "${CAM_Z:-0.10}" \
  --qx 0 --qy 0 --qz 0 --qw 1 --frame-id base_footprint --child-frame-id camera_link
fast_start ekf ros2 run robot_localization ekf_node --ros-args --params-file "$EKF_PARAMS_FILE"
if [[ "${START_DRIVER:-true}" == true ]]; then
  fast_start yahboomcar ros2 run yahboomcar_bringup Mcnamu_driver
fi
if [[ "$KEEPOUT" == 1 ]]; then
  fast_start keepout ros2 launch "$NAV2_DIR/keepout_filter_launch.py" mask:="$KEEPOUT_MASK" use_sim_time:=false
fi
fast_start nav2 ros2 launch "$NAV2_DIR/bringup_bond_launch.py" \
  slam:=False params_file:="$NAV2_PARAMS_FILE" use_sim_time:=false autostart:=True \
  use_composition:=False use_localization:=True map:="$MAP_FILE"
if [[ "$START_AI" == 1 ]]; then
  fast_start ai_tf ros2 run tf2_ros static_transform_publisher \
    --x "$CAMERA_X" --y "$CAMERA_Y" --z "$CAMERA_Z" \
    --qx -0.5 --qy 0.5 --qz -0.5 --qw 0.5 --frame-id base_link --child-frame-id ai_human_detection
  # Match the vehicle's Wi-Fi viewer settings without changing other nodes.
  jpeg_quality="${DEBUG_JPEG_QUALITY:-60}"
  ai_env=(RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS)
  profile="$SCRIPT_DIR/ddscam-publisher-fastdds.xml"
  if [[ -r "$profile" ]]; then
    ai_env+=("FASTRTPS_DEFAULT_PROFILES_FILE=$profile" "FASTDDS_DEFAULT_PROFILES_FILE=$profile")
  fi
  fast_start ai_node env "${ai_env[@]}" ros2 run ai_human_detection ai_human_detection_node --ros-args \
    -p debug_image.compressed.jpeg_quality:="$jpeg_quality" -p debug_image.jpeg_quality:="$jpeg_quality"
  fast_start person_recovery ros2 run demo_manager person_target_recovery_node \
    --ros-args --params-file "$DEMO_CONFIG/person_target_recovery.yaml"
  fast_start demo_manager ros2 run demo_manager demo_manager_node \
    --ros-args --params-file "$DEMO_CONFIG/demo_manager.yaml"
fi
demo_log "all launch commands issued (${SECONDS}s); checking topics and TF now (PID checks included)"
if [[ "$DRY_RUN" == 1 ]]; then
  demo_log "DRY_RUN: final readiness check skipped"
  exit 0
fi
# Keep the stack available for diagnosis on timeout; use the normal stop script.
if python3 "$SCRIPT_DIR/check_demo_ready.py" --timeout "$READY_TIMEOUT" --pid-file "$AI_PID_FILE" "${ready_args[@]}"; then
  demo_log "ready (${SECONDS}s total); logs=$LOG_DIR; stop=$SCRIPT_DIR/stop_demo.sh"
else
  demo_log "NOT READY (${SECONDS}s total). Processes left running; inspect $LOG_DIR."
  demo_log "Stop with $SCRIPT_DIR/stop_demo.sh before retrying."
  exit 2
fi
