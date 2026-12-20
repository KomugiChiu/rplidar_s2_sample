#!/usr/bin/env bash
# Use the same ROS domain and vendor message overlays as the AMCL demo.
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$here/lib/common.sh"
case "${1:-}" in
  --help|-h|--plan) ;;
  *) demo_source_ai_env ;;
esac
exec python3 "$here/lib/record_amcl_bag.py" --state "$RUN_DIR/state.json" "$@"
