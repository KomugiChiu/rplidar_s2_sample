#!/usr/bin/env bash
# Fixed map + AMCL + RF2O with continuous yaw-corrected scans.
# Usage: [DRY_RUN=1] [MAP_FILE=/path/map.yaml] ./start_demo_static_fast_deskew.sh
# Stop with ./stop_demo.sh. No motion or follow commands are sent.
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
  sed -n '2,4p' "$0" | sed 's/^# //'
  exit 0
fi
prefix="${DESKEW_DIR:-/nvt_ros2_example/scan_deskew}"
export FAST_DESKEW_NODE="$prefix/lib/scan_deskew/scan_deskew_node"
export DESKEW_PARAMS="${DESKEW_PARAMS:-$prefix/share/scan_deskew/config/deskew.yaml}"
if [[ ! -x "$FAST_DESKEW_NODE" || ! -r "$DESKEW_PARAMS" ]]; then
  echo "Missing deskew executable or config under $prefix" >&2
  exit 1
fi
nav="${NAV2_PARAMS_FILE:-${NAV2_DIR:-/nvt_ros2_example/nav2}/nav2_params_amcl.yaml}"
rf="${RF2O_PARAMS:-${RF2O_DIR:-/nvt_ros2_example/rf2o}/rf2o_params.yaml}"
ekf="${EKF_PARAMS_FILE:-${EKF_DIR:-/nvt_ros2_example/ekf}/ekf_params.yaml}"
cfg="$(mktemp -d /tmp/static-deskew.XXXXXXXX)"
export NAV2_PARAMS_FILE="$cfg/nav2.yaml" RF2O_PARAMS="$cfg/rf2o.yaml" EKF_PARAMS_FILE="$cfg/ekf.yaml"
python3 - "$nav" "$rf" "$ekf" <<'PY'
import os
from pathlib import Path
import sys
import yaml

def configure(src, dst, node, key, value):
    doc = yaml.safe_load(Path(src).read_text())
    params = doc[node]['ros__parameters']
    if key not in params:
        raise SystemExit(f'{src}: missing {node}.{key}')
    params[key] = value
    Path(os.environ[dst]).write_text(yaml.safe_dump(doc, sort_keys=False))

# Preserve the raw scan for costmaps and collision monitoring.
configure(sys.argv[1], 'NAV2_PARAMS_FILE', 'amcl', 'scan_topic', '/scan_deskew')
configure(sys.argv[2], 'RF2O_PARAMS', '/**', 'laser_scan_topic', '/scan_deskew')
configure(sys.argv[3], 'EKF_PARAMS_FILE', 'ekf_filter_node', 'frequency', 50.0)
PY
echo "[deskew] AMCL + RF2O: /scan_deskew, EKF: 50 Hz, runtime configs: $cfg"
exec "$here/start_demo_static_fast.sh" "$@"
