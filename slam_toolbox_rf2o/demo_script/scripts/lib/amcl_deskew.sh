#!/usr/bin/env bash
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

def configure(src, dst, node, **updates):
    doc = yaml.safe_load(Path(src).read_text())
    params = doc[node]['ros__parameters']
    for key in updates:
        if key not in params and key not in ('smooth_lagged_data', 'history_length'):
            raise SystemExit(f'{src}: missing {node}.{key}')
    params.update(updates)
    Path(os.environ[dst]).write_text(yaml.safe_dump(doc, sort_keys=False))

# Preserve the raw scan for costmaps and collision monitoring.
scan = '/scan_static' if os.environ['DEMO_PERSON_MASK'] == '1' else '/scan_deskew'
configure(sys.argv[1], 'NAV2_PARAMS_FILE', 'amcl', scan_topic=scan)
configure(sys.argv[2], 'RF2O_PARAMS', '/**', laser_scan_topic=scan)
ekf = dict(frequency=50.0)
if os.environ['DEMO_FUSION'] == '1':
    # Input is still camera_gyro_optical_frame. The Y axis maps to chassis -Z.
    # Rewind when an older scan midpoint arrives after fresh IMU samples.
    ekf.update(imu0='/gyro_corrected', imu0_config=[i == 10 for i in range(15)],
               odom0='/odom_rf2o_cov', odom0_differential=True,
               odom0_config=[i in (0, 1, 5) for i in range(15)],
               smooth_lagged_data=True, history_length=0.5)
configure(sys.argv[3], 'EKF_PARAMS_FILE', 'ekf_filter_node', **ekf)
print(f'[deskew] AMCL + RF2O: {scan}, EKF: 50 Hz')
PY
echo "[deskew] runtime configs: $cfg"
