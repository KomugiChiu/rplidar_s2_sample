#!/usr/bin/env bash
# Legacy sourced API, including for_rtabmap which owns its original PID file.
RUN_DIR="${RUN_DIR:-/tmp/demo_script}"
AI_PID_FILE="${AI_PID_FILE:-$RUN_DIR/ai_pids}"
LOG_DIR="${LOG_DIR:-$RUN_DIR}"
source "$(dirname -- "${BASH_SOURCE[0]}")/lib/common.sh"
export -n LOG_DIR
