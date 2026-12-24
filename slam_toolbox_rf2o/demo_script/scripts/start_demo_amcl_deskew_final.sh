#!/usr/bin/env bash
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec "$here/start_demo_amcl_deskew.sh" --ai --odom-fusion --person-mask "$@"
