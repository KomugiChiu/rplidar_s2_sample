#!/usr/bin/env bash
# Full person-follow demo with a fixed occupancy map + AMCL (no slam_toolbox).
#
# Order: lidar + static TF + rf2o -> RealSense/EKF -> Nav2/map_server/AMCL -> AI.
# Requires the updated $SLAM_DIR/start_slam.sh with its lidar-only "none" mode.
# The existing start_demo_static.sh continues to use slam_toolbox localization.
#
# Usage:
#   ./start_demo_static_amcl.sh
#   MAP_FILE=/path/to/map.yaml ./start_demo_static_amcl.sh
#   START_AI=0 MAP_FILE=/path/to/map.yaml ./start_demo_static_amcl.sh
#
# MAP_FILE is an occupancy-map YAML with its referenced image, not a posegraph.
# Initial pose comes from nav2_params_amcl.yaml; use RViz "2D Pose Estimate"
# if the robot starts elsewhere. Stop with ./stop_demo.sh before changing modes.
set -eo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]:-$0}")" && pwd)"
# Set the AMCL profile before the shared helpers select their mapping default.
NAV2_PARAMS_FILE="${NAV2_PARAMS_FILE:-${NAV2_DIR:-/nvt_ros2_example/nav2}/nav2_params_amcl.yaml}"
# shellcheck source=demo_common.sh
source "$SCRIPT_DIR/demo_common.sh"

# demo_common.sh defaults to slam_toolbox; override only for this entry point.
export SLAM_MODE=none
export USE_LOCALIZATION=1
export MAP_FILE="${MAP_FILE:-/nvt_ros2_example/maps/slam_map_latest.yaml}"

[ -f "$MAP_FILE" ] || demo_die "map YAML not found: $MAP_FILE (set MAP_FILE=/path/to/map.yaml)"
# Resolve image relative to the YAML, as map_server does. Support any image
# extension and quoted paths rather than assuming a matching .pgm basename.
MAP_FILE="$(python3 - "$MAP_FILE" <<'PY'
import pathlib
import sys
import yaml

try:
    path = pathlib.Path(sys.argv[1]).resolve()
    config = yaml.safe_load(path.read_text())
    image_name = config.get("image") if isinstance(config, dict) else None
    if not isinstance(image_name, str) or not image_name:
        raise ValueError("map YAML must contain a nonempty image path")
    image = pathlib.Path(image_name)
    if not image.is_absolute():
        image = path.parent / image
    if not image.is_file():
        raise ValueError(f"map image not found: {image}")
    print(path)
except (OSError, ValueError, yaml.YAMLError) as exc:
    sys.exit(f"[demo] ERROR: {exc}")
PY
)"

demo_amcl_wait_ready() {
  local topic="$1" frame="$2" label="$3"
  local info odom_info tf_out attempt
  demo_log "      waiting for $topic, /odometry/filtered and TF $frame -> base_link ..."
  for attempt in $(seq 1 30); do
    info="$(timeout 8 ros2 topic info "$topic" 2>/dev/null || true)"
    odom_info="$(timeout 8 ros2 topic info /odometry/filtered 2>/dev/null || true)"
    tf_out="$(timeout 5 ros2 run tf2_ros tf2_echo "$frame" base_link 2>&1 || true)"
    if [[ "$info" =~ Publisher\ count:\ [1-9] ]] &&
       [[ "$odom_info" =~ Publisher\ count:\ [1-9] ]] &&
       [[ "$tf_out" == *Translation* ]]; then
      demo_log "      $label ready"
      return 0
    fi
    sleep 2
  done
  demo_die "$label not ready after 30 checks; inspect $LOG_DIR and Nav2 logs. For AMCL, check the initial pose with RViz 2D Pose Estimate. Stop with $SCRIPT_DIR/stop_demo.sh before retrying."
}

demo_preflight
demo_check_not_running

echo "== start_demo_static_amcl (fixed map + AMCL) =="
echo "   domain : $ROS_DOMAIN_ID"
echo "   map    : $MAP_FILE (map_server)"
echo "   nav2   : $NAV2_PARAMS_FILE"
demo_log "AMCL initial pose uses the Nav2 parameters; adjust with RViz 2D Pose Estimate if needed."

# Reuse the lidar/static-TF PID ownership so stop_demo.sh handles this mode too.
demo_log "[1/4] LiDAR + static TF (slam_toolbox disabled)"
"$SLAM_DIR/start_slam.sh" none
"$RF2O_DIR/start.sh"
demo_start_ekf

# AMCL has not started yet: wait for odom, never for map->base_link here.
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
demo_amcl_wait_ready /scan odom LiDAR/EKF
demo_start_nav2

# map_server and AMCL are launched inside Nav2. Require their outputs before AI.
demo_amcl_wait_ready /map map map_server/AMCL
demo_wait_tf_stable
demo_start_ai
demo_print_done
