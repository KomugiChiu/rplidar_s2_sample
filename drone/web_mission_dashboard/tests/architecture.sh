#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
export ROS_DOMAIN_ID=107 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONPATH="$PWD:${PYTHONPATH:-}"
.venv/bin/python safety_monitor.py --ros-args -r /warehouse/odom:=/warehouse/test/odom &
monitor=$!
.venv/bin/python fault_injection.py &
fixture=$!
trap 'kill "$monitor" "$fixture" 2>/dev/null || true; wait || true' EXIT
.venv/bin/python tests/architecture.py
