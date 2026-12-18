#!/usr/bin/env bash
prefix="${DESKEW_DIR:-/nvt_ros2_example/scan_deskew}"
FAST_DESKEW_NODE="$prefix/lib/scan_deskew/scan_deskew_node"
DESKEW_PARAMS="${DESKEW_PARAMS:-$prefix/share/scan_deskew/config/deskew.yaml}"
[[ -x "$FAST_DESKEW_NODE" && -r "$DESKEW_PARAMS" ]] || demo_die "Missing scan_deskew executable or config"
export SLAM_PARAMS_SOURCE="${SLAM_PARAMS:-$SLAM_DIR/slam_toolbox_rf2o.yaml}"
export RF2O_PARAMS_SOURCE="${RF2O_PARAMS:-$RF2O_DIR/rf2o_params.yaml}"
export EKF_PARAMS_SOURCE="${EKF_PARAMS_FILE:-$EKF_DIR/ekf_params.yaml}"
config_dir="$RUN_DIR"
if [[ "${DRY_RUN:-0}" == 1 ]]; then
  config_dir="$(mktemp -d /tmp/deskew-config.XXXXXXXX)"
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
