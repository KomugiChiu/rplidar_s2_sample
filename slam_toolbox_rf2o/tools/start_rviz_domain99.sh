#!/usr/bin/env bash
# Launch RViz for the slam_toolbox_rf2o / nav2_1028 stack.
# ROS_DOMAIN_ID is fixed to 99 so it matches the board.
set -e

source /opt/ros/jazzy/setup.bash

# Person Follow RViz panel (buttons for /demo/* services).
if [ -f /home/user/rviz_panel_ws/install/setup.bash ]; then
    source /home/user/rviz_panel_ws/install/setup.bash
else
    echo "WARNING: person_follow_panel workspace not found" >&2
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-99}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY

# When started from the desktop there is no terminal; make sure a display is set.
if [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
    export DISPLAY=:0
fi

CONFIG="/home/user/Downloads/komugi/lidar/slam_toolbox_rf2o/rviz_slam_toolbox_rf2o.rviz"
if [ ! -f "$CONFIG" ]; then
    echo "ERROR: RViz config not found: $CONFIG" >&2
    exit 1
fi

# Restart cleanly if an old RViz is still open.
pkill -x rviz2 2>/dev/null || true
sleep 1

LOG="${LOG:-/tmp/rviz_domain99.log}"
echo "RViz: ROS_DOMAIN_ID=$ROS_DOMAIN_ID config=$CONFIG log=$LOG"
exec rviz2 -d "$CONFIG" >"$LOG" 2>&1
