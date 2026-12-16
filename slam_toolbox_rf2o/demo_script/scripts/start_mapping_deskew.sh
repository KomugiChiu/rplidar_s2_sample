#!/usr/bin/env bash
# Alternative to start_mapping.sh. Stop with the same stop_demo.sh.
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$here/demo_common.sh"
START_AI=0
prefix="${DESKEW_DIR:-/nvt_ros2_example/scan_deskew}"
node="$prefix/lib/scan_deskew/scan_deskew_node"
params="${DESKEW_PARAMS:-$prefix/share/scan_deskew/config/deskew.yaml}"
[[ -x "$node" && -r "$params" ]] || demo_die "Missing scan_deskew executable or config"
demo_preflight
export SLAM_PARAMS_SOURCE="${SLAM_PARAMS:-$SLAM_DIR/slam_toolbox_rf2o.yaml}"
export RF2O_PARAMS_SOURCE="${RF2O_PARAMS:-$RF2O_DIR/rf2o_params.yaml}"
export EKF_PARAMS_SOURCE="${EKF_PARAMS_FILE:-$EKF_DIR/ekf_params.yaml}"
config_dir="$RUN_DIR"
if [[ "${DRY_RUN:-0}" == 1 ]]; then
  config_dir="$(mktemp -d /tmp/deskew-config.XXXXXXXX)"
else
  if pgrep -f '[a]sync_slam_toolbox_node|[r]f2o_laser_odometry_node|[s]can_deskew_node|[r]plidar_node' >/dev/null; then
    demo_die "An existing stack is active. Save the map and stop that stack first."
  fi
  [[ ! -s "$AI_PID_FILE" ]] || demo_die "Check existing PID file $AI_PID_FILE first"
fi
export SLAM_PARAMS="$config_dir/deskew_slam.yaml"
export RF2O_PARAMS="$config_dir/deskew_rf2o.yaml"
export EKF_PARAMS_FILE="$config_dir/deskew_ekf.yaml"
python3 - <<'PY'
import os
from pathlib import Path
import yaml

def configure(src, dst, changes):
    doc = yaml.safe_load(Path(os.environ[src]).read_text())
    params, = [v["ros__parameters"] for v in doc.values() if "ros__parameters" in v]
    if changes.keys() - params.keys():
        raise ValueError(f"{src} missing {changes.keys() - params.keys()}")
    params.update(changes)
    Path(os.environ[dst]).write_text(yaml.safe_dump(doc, sort_keys=False))

configure("SLAM_PARAMS_SOURCE", "SLAM_PARAMS", dict(scan_topic="/scan_mapping",
          minimum_travel_distance=0.1, minimum_travel_heading=0.05, minimum_time_interval=0.1))
configure("RF2O_PARAMS_SOURCE", "RF2O_PARAMS", dict(laser_scan_topic="/scan_deskew"))
configure("EKF_PARAMS_SOURCE", "EKF_PARAMS_FILE", dict(frequency=50.0))
PY
if [[ "${DRY_RUN:-0}" == 1 ]]; then
  demo_log "Prepared configs in $config_dir. No processes started."
  exit 0
fi
demo_start_bg scan_deskew bash -c 'source /opt/ros/jazzy/setup.bash && exec "$@"' bash \
  "$node" --ros-args --params-file "$params"
pid=$!
sleep 1
kill -0 "$pid" || demo_die "Deskew failed. See $LOG_DIR/scan_deskew.log"
exec "$here/start_mapping.sh" "$@"
