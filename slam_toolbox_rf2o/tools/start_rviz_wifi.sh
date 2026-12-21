#!/usr/bin/env bash
# Use one interface by name, resolving its current address when RViz starts.
# Default: Wi-Fi. For the wired Synology LAN: RVIZ_NET_IFACE=enp3s0 ./start_rviz_wifi.sh
set -eo pipefail

ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
IFACE="${RVIZ_NET_IFACE:-wlp0s20f3}"
if [[ ! "$IFACE" =~ ^[a-zA-Z0-9_.:-]+$ ]]; then
  echo "Invalid network interface: $IFACE" >&2
  exit 1
fi
IP4="$(ip -o -4 addr show dev "$IFACE" scope global | awk '{print $4; exit}')"
if [[ -z "$IP4" ]]; then
  echo "Interface $IFACE has no IPv4 address. Connect it before starting RViz." >&2
  exit 1
fi

source /opt/ros/jazzy/setup.bash
if [[ -f "$HOME/rviz_panel_ws/install/local_setup.bash" ]]; then
  source "$HOME/rviz_panel_ws/install/local_setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-99}"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER ROS_STATIC_PEERS

PROFILE="$(mktemp /tmp/rviz-network-XXXXXX.xml)"
trap 'rm -f -- "$PROFILE"' EXIT
cat > "$PROFILE" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>rviz_selected_interface</transport_id>
      <type>UDPv4</type>
      <interfaceWhiteList><interface>${IFACE}</interface></interfaceWhiteList>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="rviz_selected_interface" is_default_profile="true">
    <rtps>
      <useBuiltinTransports>false</useBuiltinTransports>
      <userTransports><transport_id>rviz_selected_interface</transport_id></userTransports>
    </rtps>
  </participant>
</profiles>
EOF
export FASTDDS_DEFAULT_PROFILES_FILE="$PROFILE"
export FASTRTPS_DEFAULT_PROFILES_FILE="$PROFILE"
echo "RViz: interface=$IFACE IPv4=$IP4 ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "Restart RViz after changing networks or IP addresses."
if [[ $# -eq 0 ]]; then
  set -- -d "$ROOT_DIR/rviz_slam_toolbox_rf2o.rviz"
fi
rviz2 "$@"
