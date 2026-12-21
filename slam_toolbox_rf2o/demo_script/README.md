[English] | [繁體中文](README.zh-TW.md)

# demo_script

## Record AMCL comparison bags

After the demo reports READY, run `./record_amcl_bag.sh --label route_01` in the same
ROS domain. Stop with Ctrl+C before stopping the demo, or add `--seconds 120`.
Use `--plan` to list topics. Share the entire trial directory under `~/amcl_bags`.
The recorder checks message counts against the active demo features. Use independent
distance and angle measurements to assess accuracy. Recordings include maps, person
positions and velocity commands. Only replay in an isolated domain away from the robot.
See the [paired test procedure](README.zh-TW.md#錄製-amcl-對照實驗).

## Optional AMCL odometry tests

Use matching builds of `scan_deskew` and `demo_script`. Both flags below imply
deskew. The existing launch defaults and WebUI are unchanged.

- `--odom-fusion` enables optical Y rate updates after a stationary calibration
  of at least two seconds. Keep the vehicle still until READY. A 0.5 s EKF
  history handles delayed LiDAR poses. The RF2O pose standard deviation floors
  are 0.02 m and 0.05 rad. The corrected Y rate uses 0.010 rad/s as its
  standard deviation. Validate these initial values on the vehicle.
- `--person-mask` requires AI with the PersonInfoArray C++ message and introspection libraries and static TF. Tracked detections
  within 100 ms of the scan mask nearby returns within 0.30 m in the laser
  plane. RF2O and AMCL use `/scan_static`. Both costmaps and the collision
  monitor retain `/scan`. Missing TF, stale data, deskew fallback and masks
  removing over 25% of valid returns pass the whole scan through.

Run `./start_demo.sh --mode amcl --ai --odom-fusion --person-mask --plan` to
inspect the selection. Drop `--plan` to launch. Stop with `./stop_demo.sh`
before switching back to `./start_demo.sh --mode amcl --deskew --ai`.
See the [test procedure](README.zh-TW.md#靜態地圖里程計實驗) for details.

## Fast localization

Use `./start_demo.sh --mode localization` or `./start_demo_localization.sh`. The launcher checks the posegraph and data pair in SLAM_PARAMS, starts slam_toolbox alongside Nav2 with Nav2 localization disabled, then checks PIDs, sensors, TF, active Nav2 lifecycle states and the slam_toolbox map publisher. Add --no-ai for navigation-only tests.

## Unified entry point

Run from `/nvt_ros2_example/demo_script` on the board. The original shortcuts
forward to this entry point. Run without arguments to launch online mapping with AI, or select Mapping with AI in the WebUI. Explicit
mapping defaults to AI off. Other modes default to AI on. Override with
`--ai`, `--no-ai`, `--keepout` or `--no-keepout`. Start the camera first in all modes. The remaining nodes launch in parallel after a continuous 0.5 s gyro window. A camera that exits during warmup gets one retry. Legacy --fast arguments and shortcut names remain accepted.
Localization loads a posegraph and rejects deskew. Use `--plan` for a
side-effect-free option summary. Stop before changing modes. The status
script reports the last launcher state. WebUI adds live checks.

```bash
./start_demo.sh --mode mapping --deskew --plan
./start_demo.sh --mode mapping --deskew
./record_map.sh slam_map_latest
./stop_demo.sh
./start_demo.sh --mode amcl --deskew --ai --map /nvt_ros2_example/maps/slam_map_latest.yaml
./status_demo.sh
./stop_demo.sh
```

Maps default to `/nvt_ros2_example/maps`. Set `MAP_DIR` to change the directory.

| Shortcut | start_demo.sh |
|---|---|
| start_mapping.sh | --mode mapping --no-ai |
| start_mapping_deskew.sh | --mode mapping --deskew --no-ai |
| start_demo_localization.sh | --mode localization |
| start_demo_amcl.sh | --mode amcl |
| start_demo_amcl_deskew.sh | --mode amcl --deskew |
| start_demo_amcl_deskew_for_testing.sh | --mode amcl --deskew --ai --odom-fusion --person-mask |

## Fast static-map startup

`scripts/start_demo_amcl.sh` starts a fixed YAML map + AMCL demo. It
launches LiDAR/static TF, RF2O, RealSense/EKF, Nav2/chassis, AI, recovery and
demo_manager without intermediate topic/TF waits or fixed startup sleeps.
After all launch commands have been issued, `check_demo_ready.py` uses one
shared deadline (default 60 seconds) to check actual sensor/AI messages, a
loaded `/map`, and `map -> base_link/laser` TF at scan time. It does not start
following or send velocity commands. Event topics are not readiness gates.

```bash
MAP_FILE=/nvt_ros2_example/maps/slam_map_latest.yaml ./start_demo_amcl.sh
START_AI=0 READY_TIMEOUT=90 ./start_demo_amcl.sh
DRY_RUN=1 ./start_demo_amcl.sh  # validate input files and print commands
./stop_demo.sh
```

The script uses `nav2_params_amcl.yaml`; override `NAV2_PARAMS_FILE` when
needed. RealSense starts in an isolated system ROS environment so AI/vendor
overlays cannot select a camera build requiring an unavailable librealsense
ABI. Override `REALSENSE_SETUP` to use another compatible camera installation.
RF2O must include this repository's `rf2o_laser_tf_retry.patch`, since
the laser mounting TF may arrive after RF2O starts. AMCL needs the correct
initial pose (parameters or RViz 2D Pose Estimate). A failed final check exits
with status 2 and leaves the stack running for diagnosis; inspect the printed
logs and stop it before retrying. Every process group is recorded in the usual
demo PID file, so `stop_demo.sh` handles this mode too. Install/deploy both the
new shell script and `check_demo_ready.py` together. This is an additional
entry point; existing startup modes keep their readiness gates.

Entry points:

```text
start_demo.sh                 mapping mode + AI
start_demo_localization.sh    slam_toolbox localization mode + AI
start_demo_amcl.sh            fixed map + AMCL + AI
start_demo_amcl_deskew.sh     fixed map + AMCL + deskew + AI
start_mapping.sh              mapping mode, no AI
```

`start_demo.sh`, `start_demo_localization.sh` and `start_demo_amcl.sh` start all four layers:

```text
1. RPLIDAR S2 + rf2o + slam_toolbox
2. RealSense + EKF
3. Nav2 + chassis driver
4. AI detection + demo_manager runtime (demo_manager_node + person_target_recovery_node)
```

`start_mapping.sh` starts layers 1-3 only, so you can drive the robot with
RViz goals while building a map, then save it with `record_map.sh`.

## Build layout

Source layout:

```text
scripts/                  start/stop/demo_common + record_map
scripts/lib/              shared helpers and deskew parameters
scripts/for_rtabmap/      RTAB-Map demo scripts + READMEs
```

Build with colcon:

```bash
cd slam_toolbox_rf2o
colcon build --merge-install --packages-select demo_script_bringup
```

Deploy the complete install tree:

```text
install/start_demo.sh
install/start_demo_localization.sh
install/start_demo_amcl.sh
install/start_demo_amcl_deskew.sh
install/start_mapping_deskew.sh
install/status_demo.sh
install/restart_realsense.py
install/lib/
install/check_demo_ready.py
install/start_mapping.sh
install/stop_demo.sh
install/record_map.sh
install/demo_common.sh
install/for_rtabmap/start_demo.sh
install/for_rtabmap/stop_demo.sh
install/for_rtabmap/README.md
install/for_rtabmap/README.zh-TW.md
```

Copy `install/.` to:

```text
/nvt_ros2_example/demo_script/
```

Do not copy an `install/` subdirectory to the board.

## 1. Files

| File | Purpose |
|---|---|
| `scripts/start_demo.sh` | Full demo, slam_toolbox mapping mode + AI |
| `scripts/start_demo_localization.sh` | Full demo, slam_toolbox localization mode + AI |
| `scripts/start_demo_amcl.sh` | Full demo, map_server fixed map + AMCL + AI |
| `scripts/start_demo_amcl_deskew.sh` | Full demo, fixed map + AMCL + deskew + AI |
| `scripts/start_mapping.sh` | Mapping stack: SLAM + EKF + Nav2, no AI |
| `scripts/record_map.sh` | Save pgm/yaml + posegraph (calls `$SLAM_DIR/save_map.sh`) |
| `scripts/stop_demo.sh` | Stop the stack started by any start script |
| `scripts/demo_common.sh` | Shared helpers (sourced by the start scripts) |
| `scripts/for_rtabmap/start_demo.sh` | Full RTAB-Map demo + AI |
| `scripts/for_rtabmap/stop_demo.sh` | Stop the RTAB-Map demo |

## 2. Mapping vs. localization

| | `start_demo.sh` | `start_demo_localization.sh` | `start_mapping.sh` |
|---|---|---|---|
| SLAM mode | `mapping` | `localization` | `mapping` |
| SLAM params | `$SLAM_DIR/slam_toolbox_rf2o.yaml` | `$SLAM_DIR/slam_toolbox_localization.yaml` | `$SLAM_DIR/slam_toolbox_rf2o.yaml` |
| Posegraph | not required | required | not required |
| Builds a new map | yes | no | yes |
| Starts EKF + Nav2 | yes | yes | yes |
| Starts AI | yes | yes | no |

Mapping workflow:

```bash
./start_mapping.sh
# Drive with RViz 2D Goal Pose / NavigateToPose to build the map
./record_map.sh demo_map
./stop_demo.sh
```

`record_map.sh` writes:

```text
maps/demo_map.pgm
maps/demo_map.yaml
maps/demo_map.posegraph
maps/demo_map.data
```

It must be called while mapping mode is running.

For localization, the posegraph is read from `map_file_name` in the
localization yaml:

```text
<map_file_name>.posegraph
<map_file_name>.data
```

Create one while mapping:

```bash
./start_mapping.sh
./record_map.sh demo_map
./stop_demo.sh
```

Then set `map_file_name` in `slam_toolbox_localization.yaml`.

## 3. Usage

Run from the deployed prefix (`/nvt_ros2_example/demo_script`) or from
`demo_script/scripts` in the source tree.

Mapping demo:

```bash
cd /nvt_ros2_example/demo_script
./start_demo.sh
```

Static/localization demo:

```bash
cd /nvt_ros2_example/demo_script
./start_demo_localization.sh
```

AMCL fixed-map demo:

```bash
cd /nvt_ros2_example/demo_script
MAP_FILE=/nvt_ros2_example/maps/slam_map_latest.yaml ./start_demo_amcl.sh
```

This entry point starts no slam_toolbox node. `map_server` publishes the fixed
`/map`, AMCL publishes `map → odom`, and the shared rf2o, RealSense/EKF, Nav2,
chassis and AI helpers handle the rest. Temporary obstacles belong to Nav2's
laser obstacle layers and do not alter the fixed `/map`.

- `MAP_FILE` defaults to `/nvt_ros2_example/maps/slam_map_latest.yaml`; supply
  the occupancy-map YAML and its referenced image, not `.posegraph`/`.data`.
- `NAV2_PARAMS_FILE` defaults to `$NAV2_DIR/nav2_params_amcl.yaml` and can be overridden.
- AMCL's initial pose comes from that parameter file. Use RViz **2D Pose Estimate**
  if the robot starts elsewhere. AI starts only after localization TF is ready.
- `START_AI=0` starts localization/navigation only. Stop with `./stop_demo.sh`.
- Stop the previous demo before changing modes. Deploy updated
  `demo_script_bringup` and `slam_toolbox_bringup` together: the new entry point
  requires `start_slam.sh none` for LiDAR/static TF startup.

Mapping stack without AI:

```bash
cd /nvt_ros2_example/demo_script
./start_mapping.sh
```

Save the map while mapping:

```bash
./record_map.sh demo_map
```

Stop any of them:

```bash
./stop_demo.sh
```

Useful variants:

```bash
START_AI=0 ./start_demo.sh          # SLAM + EKF + Nav2 only
SLAM_PARAMS=/path/to/other.yaml ./start_demo_localization.sh
NAV2_PARAMS_FILE=$NAV2_DIR/nav2_params_plugin.yaml ./start_demo.sh
```

## 4. Environment variables

| Variable | Default | Description |
|---|---|---|
| `ROS_DOMAIN_ID` | `99` | DDS domain |
| `START_AI` | `1` | Start AI/recovery/demo manager |
| `NAV2_PARAMS_FILE` | `$NAV2_DIR/nav2_params_plugin.yaml` | Nav2 params |
| `SLAM_PARAMS` | `$SLAM_DIR/...` yaml | SLAM params |
| `SLAM_DIR` | `/nvt_ros2_example/slam_toolbox` | Standalone SLAM scripts |
| `RF2O_DIR` | `/nvt_ros2_example/rf2o` | Standalone rf2o scripts |
| `NAV2_DIR` | `/nvt_ros2_example/nav2` | Standalone Nav2 scripts |
| `EKF_DIR` | `/nvt_ros2_example/ekf` | Standalone EKF scripts |
| `START_REALSENSE` | `0` | Keep at 0; EKF starts the camera |
| `CAMERA_X` / `CAMERA_Y` / `CAMERA_Z` | `0.0` / `0.0` / `0.0` | AI TF offset |
| `LOG_DIR` | /tmp/demo_script/logs | Process output |
| `RUN_DIR` | /tmp/demo_script | State and PID root |
| `TOPIC_WAIT` | `20` | Seconds to wait for each topic |
| `DEMO_READY_WAIT` | `40` | Longer (non-fatal) wait for `/demo/person_markers`, mainly for localization mode |

`START_REALSENSE=1` is not useful here: the demo starts the camera through EKF.
If no camera is running, the script exits with an error.

In localization mode (`start_demo_localization.sh`) slam_toolbox loads a posegraph, so
the `map` frame can briefly disappear while TF buffers fill. The script now
waits for `map -> base_link` to be stable (3 consecutive lookups) before
starting Nav2/AI, and gives demo_manager up to `DEMO_READY_WAIT` seconds to
publish `/demo/person_markers`. A timeout there is only a warning — the demo
still starts; the marker topic normally appears a few seconds later.

## 5. What each layer starts

### SLAM

Called through `$SLAM_DIR` + `$RF2O_DIR`:

```text
rplidar_node
rf2o_laser_odometry_node
base_footprint -> base_link -> laser static TFs
slam_toolbox (online_async or localization)
```

### EKF

Called through `$EKF_DIR/start_ekf.sh`:

```text
realsense2_camera
base_footprint -> camera_link static TF
robot_localization ekf_node
```

### Nav2

The standard launcher starts the following Nav2 components:

```text
controller_server (DeadbandController plugin)
planner_server / smoother_server / behavior_server
bt_navigator / waypoint_follower / route_server / docking_server
velocity_smoother / collision_monitor
keepout container
yahboomcar Mcnamu_driver
```

### AI

Started directly by the script (or via vendor helpers):

```text
ai_human_detection_node
person_follow_independent_bringup ai_tf_only.launch.py
$DEMO_INSTALL/start_demo_only.sh
  |- person_target_recovery_node   (config/person_target_recovery.yaml)
  `- demo_manager_node             (config/demo_manager.yaml)
```

The AI node uses the camera started by EKF, so no second RealSense is needed.

Since demo_manager runtime 1.1.0 both nodes live in the `demo_manager` package,
so `start_demo_only.sh` is what brings the pair up (and
`stop_demo_only.sh` brings it down). The old standalone
`person_target_recovery` prefix is no longer used.

Installed runtime: `demo_manager` 1.1.0 at
`$DEMO_INSTALL` (`/nvt_ros2_example/demo_manager/install`, mirrored at
`/root/ros2_ws/install/demo_manager`). `stop_demo_only.sh` first calls the
`/demo/stop` service, then falls back to SIGTERM/SIGKILL.

The vendor tarball's `setup.bash`/`setup.sh` chained a build-machine
`ai_human_detection` prefix and ran `sudo apt-get install` on every source;
both were removed after installation (see the deploy notes in the repo).

## 6. Startup

`start_demo.sh` parses the selected mode and calls `lib/launch_stack.sh` to
start the sensors, odometry, SLAM or AMCL, Nav2 and optional AI. After all
launches are issued, `check_demo_ready.py` checks streams, TF, PIDs and Nav2
lifecycle within a shared deadline. `start_mapping.sh` defaults to AI off.

The standard modes launch ROS processes directly. Keep the standalone SLAM
and Nav2 scripts for subsystem diagnostics, RTAB-Map and
legacy workflows. `stop_demo.sh` still uses the lower-level stop scripts for
legacy PID files and standalone modules.

## 7. Logs and stop

The launcher passes LOG_DIR to child modules. Fast tracks all process groups in stack.pids. Standalone tools keep subsystem PID files. AI_PID_FILE still overrides the supervisor PID list. Run `./stop_demo.sh` to stop the stack. It also recognizes legacy ai_pids. Use the separate for_rtabmap pair for RTAB-Map.

```text
/tmp/demo_script/
  state.json
  pids/stack.pids
  logs/startup.log
  logs/stop.log
  logs/<component>.log
```

## 8. Notes

```text
- `start_mapping.sh` starts SLAM + EKF + Nav2, but no AI.
- Mapping demo (`start_demo.sh`) and `start_mapping.sh` do not need a posegraph.
- Static demo requires .posegraph + .data; save them in mapping mode.
- The camera is owned by EKF; do not start a second RealSense.
- rf2o is started separately by `$RF2O_DIR/start.sh`; slam_toolbox does not start it.
- Nav2 default here is DeadbandController (simple mode).
- START_AI=0 is useful when only bringing up navigation.
- The AI helper scripts source the vendor workspaces themselves; this folder
  only provides the orchestration and logging.
- The colcon package name is `demo_script_bringup`; the deployed prefix is
  `/nvt_ros2_example/demo_script`.
```
