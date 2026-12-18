#!/usr/bin/env bash
demo_start_nav2() {
  demo_log "[3/4] Nav2 + chassis driver"
  # The caller already verified the inputs: /map + map->base_link for SLAM,
  # or /scan + odom->base_link for AMCL, plus /odometry/filtered in both modes.
  # Skip start_nav2.sh's duplicate
  # preflight: under load its repeated ROS 2 CLI probes can fail spuriously.
  SKIP_CHECK=1 PARAMS_FILE="$NAV2_PARAMS_FILE" "$NAV2_DIR/start_nav2.sh"
}
