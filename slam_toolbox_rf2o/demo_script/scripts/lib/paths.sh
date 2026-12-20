#!/usr/bin/env bash
# Keep subsystem PID directories independent from the demo supervisor.
RUN_DIR="${RUN_DIR:-/tmp/demo_script}"
export -n RUN_DIR
export LOG_DIR="${LOG_DIR:-$RUN_DIR/logs}"
AI_PID_FILE="${AI_PID_FILE:-$RUN_DIR/pids/stack.pids}"
demo_state() {
  local tmp map=null
  tmp=$(mktemp "$RUN_DIR/state.XXXXXX")
  if [[ ${DEMO_MODE:-} == amcl ]]; then
    map=$(python3 -c 'import json, sys; print(json.dumps(sys.argv[1]))' "${MAP_FILE##*/}")
  fi
  printf '{"status":"%s","mode":"%s","ai":%s,"deskew":%s,"fast":%s,"keepout":%s,"updated":%s,"map":%s,"odom_fusion":%s,"person_mask":%s}\n' \
    "$1" "${DEMO_MODE:-}" "${START_AI:-0}" "${DEMO_DESKEW:-0}" "${DEMO_FAST:-0}" "${KEEPOUT:-0}" "$(date +%s)" "$map" \
    "${DEMO_FUSION:-0}" "${DEMO_PERSON_MASK:-0}" > "$tmp"
  mv -f "$tmp" "$RUN_DIR/state.json"
}
demo_lock() {
  mkdir -p "$RUN_DIR" "$LOG_DIR" "$(dirname "$AI_PID_FILE")"
  exec 9>"$RUN_DIR/control.lock"
  flock -n 9 || { echo 'Another start/stop operation is running' >&2; exit 1; }
}
