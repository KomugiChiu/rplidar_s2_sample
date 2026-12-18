#!/usr/bin/env bash
set -eo pipefail
state="${RUN_DIR:-/tmp/demo_script}/state.json"
if [[ -r "$state" ]]; then cat "$state"; else echo '{"status":"UNKNOWN"}'; fi
