#!/usr/bin/env bash
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export START_AI=0
exec "$here/start_demo.sh" --mode mapping --deskew "$@"
