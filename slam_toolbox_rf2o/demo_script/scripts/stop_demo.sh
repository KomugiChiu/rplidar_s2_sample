#!/usr/bin/env bash
set -eo pipefail
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/lib/paths.sh"
if [[ ! -s "$AI_PID_FILE" && -s "$RUN_DIR/ai_pids" ]]; then AI_PID_FILE="$RUN_DIR/ai_pids"; fi
if [[ ${DRY_RUN:-0} == 1 ]]; then source "$SCRIPT_DIR/lib/stop.sh"; exit; fi
demo_lock
unset START_AI DEMO_MODE DEMO_FAST DEMO_DESKEW KEEPOUT
demo_state STOPPING
trap 'demo_state FAILED' EXIT
( source "$SCRIPT_DIR/lib/stop.sh" ) 9>&- 2>&1 | tee "$LOG_DIR/stop.log"
demo_state STOPPED
trap - EXIT
