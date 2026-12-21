#!/usr/bin/env bash
set -eo pipefail
export ROS_DOMAIN_ID=109 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
"${1:?pass path to scan_deskew_node}" --ros-args -r /scan:=/trial/input \
  -r /camera/camera/gyro/sample:=/trial/gyro -r /scan_deskew:=/trial/odom \
  -r /scan_mapping:=/trial/map -r /scan_static:=/trial/static -p person_mask:=true &
pid=$!
trap 'kill -INT "$pid" || true; wait "$pid" || true' EXIT
python3 "$(dirname "$0")/gating.py"
