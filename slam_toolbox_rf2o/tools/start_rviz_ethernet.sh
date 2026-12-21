#!/usr/bin/env bash
# Prefer wired LAN; fall back to Wi-Fi if Ethernet has no IPv4 address.
set -eo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
has_ipv4() {
  [[ -n "$(ip -o -4 addr show dev "$1" scope global 2>/dev/null)" ]]
}

if has_ipv4 enp3s0; then
  export RVIZ_NET_IFACE=enp3s0
elif has_ipv4 wlp0s20f3; then
  export RVIZ_NET_IFACE=wlp0s20f3
  echo "Ethernet has no IPv4 address; using Wi-Fi."
else
  echo "Ethernet and Wi-Fi have no IPv4 address. Connect a network and try again." >&2
  exit 1
fi

exec "$SCRIPT_DIR/start_rviz_wifi.sh" "$@"
