#!/usr/bin/env bash
demo_source_ai_env() {
  # shellcheck disable=SC1090
  source /opt/ros/jazzy/setup.bash
  demo_source_if_exists "$REALSENSE_WS" || true
  demo_source_if_exists "$DEMO_WS/install" || true
  # AI last, so the vendor package wins over the message-only kit package.
  demo_source_if_exists "$AI_WS" || true
  demo_source_if_exists "$DEMO_INSTALL" || true
}

demo_start_ai() {
  [ "$START_AI" = "1" ] || { demo_log "[4/4] AI disabled (START_AI=0)"; return 0; }

  demo_log "[4/4] AI + person recovery + demo manager"
  demo_source_ai_env

  ros2 pkg prefix ai_human_detection >/dev/null 2>&1 \
    || demo_die "ai_human_detection not found"
  # Retry the CLI, and fall back to checking the installed executable file:
  # a transient empty `ros2 pkg executables` under load must not abort step 4.
  if ! demo_has_executable ai_human_detection ai_human_detection_node; then
    if [ -x "$AI_WS/ai_human_detection/lib/ai_human_detection/ai_human_detection_node" ] || \
       [ -x "/nvt_ros2_example/ai_human_detection/ai_human_detection/lib/ai_human_detection/ai_human_detection_node" ] || \
       [ -x "/root/ros2_ws/install/ai_human_detection/ai_human_detection/lib/ai_human_detection/ai_human_detection_node" ]; then
      demo_log "WARN (non-fatal): ai_human_detection_node not reported by ros2 CLI; file exists, continuing"
    else
      demo_die "ai_human_detection_node not found (check AMENT_PREFIX_PATH; workspace ai_human_detection may shadow the vendor package)"
    fi
  fi
  if ! demo_has_executable demo_manager person_target_recovery_node; then
    # Include the absolute default paths as well, in case DEMO_INSTALL /
    # DEMO_WS were overridden by the caller.
    if [ -x "$DEMO_INSTALL/demo_manager/lib/demo_manager/person_target_recovery_node" ] || \
       [ -x "/nvt_ros2_example/demo_manager/install/demo_manager/lib/demo_manager/person_target_recovery_node" ] || \
       [ -x "$DEMO_WS/install/demo_manager/demo_manager/lib/demo_manager/person_target_recovery_node" ] || \
       [ -x "/root/ros2_ws/install/demo_manager/demo_manager/lib/demo_manager/person_target_recovery_node" ]; then
      demo_log "WARN (non-fatal): person_target_recovery_node not reported by ros2 CLI; file exists, continuing"
    else
      demo_log "DEBUG demo_manager: DEMO_INSTALL=$DEMO_INSTALL DEMO_WS=$DEMO_WS"
      demo_log "DEBUG prefix=$(ros2 pkg prefix demo_manager 2>&1 || true)"
      demo_die "person_target_recovery_node not found in demo_manager"
    fi
  fi
  demo_prefix="$(ros2 pkg prefix demo_manager 2>/dev/null || true)"
  case "$demo_prefix" in
    "$DEMO_INSTALL"/*) ;;
    *) demo_die "demo_manager resolves to '${demo_prefix:-<none>}', expected under $DEMO_INSTALL" ;;
  esac

  if [ "$START_REALSENSE" = "1" ] && ! pgrep -f '[r]ealsense2_camera_node' >/dev/null 2>&1; then
    demo_die "START_REALSENSE=1 but no camera is running; start EKF first"
  fi

  if [ ! -e /dev/nvt_gfx0 ]; then
    demo_log "loading nvt_gfx kernel module"
    modprobe nvt_gfx 2>/dev/null || demo_log "WARN: modprobe nvt_gfx failed"
  fi

  demo_start_bg ai_node ros2 run ai_human_detection ai_human_detection_node
  demo_wait_topic /person_infos "$TOPIC_WAIT" "AI node" || true

  demo_start_bg ai_tf "$KIT_DIR/tools/start_ai_tf_only.sh" \
    camera_x:="$CAMERA_X" camera_y:="$CAMERA_Y" camera_z:="$CAMERA_Z"

  # v1.1.0 launcher: person_target_recovery_node first, then
  # demo_manager_node; it exits when either of them dies.
  demo_start_bg demo_runtime "$DEMO_INSTALL/start_demo_only.sh"
  demo_wait_topic /person_infos_stable "$TOPIC_WAIT" "person target recovery" || true
  demo_wait_topic /demo/person_markers "$DEMO_READY_WAIT" "demo manager" || \
    demo_log "WARN (non-fatal): /demo/person_markers not seen after ${DEMO_READY_WAIT}s; startup continues"
}
