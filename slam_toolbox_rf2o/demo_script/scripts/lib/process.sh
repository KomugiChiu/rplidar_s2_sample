#!/usr/bin/env bash
demo_start_bg() {
  local name="$1"; shift
  local logfile="$LOG_DIR/$name.log"

  if [ "${DRY_RUN:-0}" = "1" ]; then
    demo_log "DRY_RUN: $name: $*"
    return 0
  fi

  setsid "$@" </dev/null >"$logfile" 2>&1 &
  local pid=$!
  echo "$pid $name" >> "$AI_PID_FILE"
  demo_log "$name started pid=$pid log=$logfile"
}
