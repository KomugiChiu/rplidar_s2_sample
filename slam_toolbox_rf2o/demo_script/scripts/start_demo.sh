#!/usr/bin/env bash
set -eo pipefail
export SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/lib/paths.sh"
usage() {
  echo 'start_demo.sh --mode mapping|localization|amcl [--ai|--no-ai] [--deskew] [--odom-fusion] [--person-mask] [--map FILE] [--keepout|--no-keepout] [--plan]'
  echo 'AMCL only: --odom-fusion and --person-mask imply deskew. The mask requires AI.'
  echo 'No mode: mapping with AI. Explicit mapping defaults to AI off. Camera warms up before parallel launch.'
}
bad() { echo "Invalid demo options: $*" >&2; usage >&2; exit 64; }
mode='' fast=1 deskew=0 plan=0 map_arg=0 fusion=0 mask=0
while (($#)); do
  case "$1" in
    --mode) [[ -n "${2:-}" && -z "$mode" ]] || bad "$1"; mode=$2; shift ;;
    --map) [[ -n "${2:-}" && "$2" != -* ]] || bad "$1"; export MAP_FILE="$2"; map_arg=1; shift ;;
    --fast) ;; # Compatibility with existing callers
    --deskew) deskew=1 ;;
    --odom-fusion) fusion=1; deskew=1 ;;
    --person-mask) mask=1; deskew=1 ;;
    --ai) START_AI=1 ;;
    --no-ai) START_AI=0 ;;
    --keepout) KEEPOUT=1 ;;
    --no-keepout) KEEPOUT=0 ;;
    --plan) plan=1 ;;
    --help|-h) usage; exit 0 ;;
    *) bad "$1" ;;
  esac
  shift
done
if [[ -z "$mode" ]]; then mode=mapping; START_AI=${START_AI:-1}; fi
entry=launch_stack
case "$mode" in
  mapping) START_AI=${START_AI:-0} ;;
  localization) [[ $deskew == 0 ]] || bad 'localization + deskew' ;;
  amcl) export MAP_FILE="${MAP_FILE:-${MAP_DIR:-/nvt_ros2_example/maps}/slam_map_latest.yaml}" ;;
  *) bad "$mode" ;;
esac
[[ $mode == amcl || $map_arg == 0 ]] || bad 'map requires AMCL'
export START_AI=${START_AI:-1} KEEPOUT=${KEEPOUT:-1}
[[ $START_AI$KEEPOUT =~ ^[01]{2}$ ]] || bad 'invalid AI or keepout value'
[[ $mode == amcl || $fusion$mask == 00 ]] || bad 'odometry options require AMCL'
[[ $mask == 0 || $START_AI == 1 ]] || bad '--person-mask requires AI'
export DEMO_FUSION=$fusion DEMO_PERSON_MASK=$mask
export DEMO_MODE=$mode DEMO_DESKEW=$deskew DEMO_FAST=$fast
echo "mode=$mode entry=$entry ai=$START_AI deskew=$deskew fast=$fast keepout=$KEEPOUT"
if [[ $fusion$mask != 00 ]]; then echo "odom_fusion=$fusion person_mask=$mask"; fi
if [[ $plan == 1 ]]; then exit 0; fi
launch() { source "$SCRIPT_DIR/lib/$entry.sh"; }
if [[ ${DRY_RUN:-0} == 1 ]]; then
  if [[ $entry == launch_stack ]]; then launch; fi
  exit 0
fi
demo_lock
for file in "$AI_PID_FILE" "$RUN_DIR/ai_pids"; do
  [[ -s "$file" ]] || continue
  while read -r pid name; do
    if [[ $pid =~ ^[1-9][0-9]*$ ]] && kill -0 "$pid" 2>/dev/null; then
      echo "$name ($pid) running. Stop the demo first." >&2; exit 1
    fi
  done < "$file"
  if [[ "$file" != "$AI_PID_FILE" ]]; then mv "$file" "$file.stale"; fi
done
# A dead entry from a previous launch must not be appended to a new PID list.
: > "$AI_PID_FILE"
demo_state STARTING
trap 'demo_state FAILED' EXIT
# Background ROS processes must never inherit the supervisor lock.
( launch ) 9>&- 2>&1 | tee "$LOG_DIR/startup.log"
if [[ $fast == 1 ]]; then demo_state READY; else demo_state STARTED; fi
trap - EXIT
