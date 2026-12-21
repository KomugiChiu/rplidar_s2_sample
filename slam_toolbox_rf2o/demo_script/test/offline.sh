#!/usr/bin/env bash
# No ROS installation or robot required. All launches are plans or dry runs.
set -euo pipefail
cd "$(dirname "$0")/../.."
scripts="$PWD/demo_script/scripts"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
export RUN_DIR="$tmp/run" LOG_DIR="$tmp/logs" AI_PID_FILE="$tmp/run/pids/stack.pids"
for f in "$scripts"/*.py; do python3 -c 'import sys; compile(open(sys.argv[1]).read(),sys.argv[1],"exec")' "$f"; done
for f in "$scripts"/*.sh "$scripts"/lib/*.sh; do bash -n "$f"; done
check() { local name=$1; shift; [[ $("$scripts/$name.sh" --plan) == "$("$scripts/start_demo.sh" "$@" --plan)" ]]; }
"$scripts/record_amcl_bag.sh" --plan > "$tmp/topics"
for topic in /map /tf_static /scan /scan_static /person_infos /gyro_corrected /odom_rf2o_cov /amcl_pose; do
  grep -Fxq "$topic" "$tmp/topics"
done
if grep -q 'image' "$tmp/topics"; then exit 1; fi
check start_mapping --mode mapping
check start_mapping_deskew --mode mapping --deskew
check start_demo_localization --mode localization
check start_demo_amcl --mode amcl
check start_demo_amcl_deskew --mode amcl --deskew
check start_demo_amcl_deskew_for_testing --mode amcl --deskew --ai --odom-fusion --person-mask
check start_demo --mode mapping --ai
for args in 'localization --deskew' 'mapping --map foo' 'mapping --bogus' 'wrong' \
    'mapping --odom-fusion' 'mapping --person-mask' 'amcl --person-mask --no-ai'; do
  if "$scripts/start_demo.sh" --plan --mode $args 2>/dev/null; then exit 1; fi
done
export NAV2_DIR="$PWD/nav2_1028/scripts" NAV2_PARAMS_FILE="$PWD/nav2_1028/config/nav2_params_amcl.yaml"
export EKF_DIR="$PWD/ekf/scripts" EKF_PARAMS_FILE="$PWD/ekf/config/ekf_params.yaml"
export RF2O_DIR="$PWD/rf2o/files" SLAM_DIR="$PWD/slam_toolbox/scripts" SLAM_PARAMS="$PWD/slam_toolbox_rf2o.yaml"
export DEMO_CONFIG="$tmp/ai"
mkdir -p "$DEMO_CONFIG"
touch "$DEMO_CONFIG"/{demo_manager,person_target_recovery}.yaml
export MAP_FILE="$PWD/map_slamtoolbox_rf2o_02.yaml" START_AI=0 DRY_RUN=1
export DESKEW_DIR="$tmp" DESKEW_PARAMS="$PWD/scan_deskew/config/deskew.yaml"
mkdir -p "$tmp/lib/scan_deskew"
ln -s /bin/false "$tmp/lib/scan_deskew/scan_deskew_node"
"$scripts/start_demo_amcl.sh" > "$tmp/plain"
"$scripts/start_demo_amcl_deskew.sh" > "$tmp/deskew"
"$scripts/start_demo_amcl.sh" --odom-fusion --no-ai > "$tmp/fusion"
"$scripts/start_demo_amcl.sh" --person-mask --ai > "$tmp/mask"
"$scripts/start_demo_amcl_deskew_for_testing.sh" > "$tmp/both"
for variant in fusion mask both; do
  if grep -q "launch odometry_inputs:" "$tmp/$variant"; then exit 1; fi
  grep -q "launch scan_deskew:" "$tmp/$variant"
done
START_DRIVER=false "$scripts/start_demo_amcl_deskew_for_testing.sh" > "$tmp/still"
if grep -Eq 'Mcnamu_driver|launch yahboomcar:' "$tmp/still"; then exit 1; fi
grep -q 'launch realsense:.*gyro_fps:=200' "$tmp/still"
python3 - "$tmp/still" <<'PYTEST'
import sys
text = open(sys.argv[1]).read()
assert text.index('launch realsense:') < text.index('launch nav2:') < text.index('launch rplidar:')
PYTEST
grep -q "person_mask:=true" "$tmp/mask"
grep -q "person_mask:=true" "$tmp/both"
grep -q "publish_corrected_gyro:=true" "$tmp/both"
grep -q 'publish_corrected_gyro:=true' "$tmp/fusion"
if grep -q 'odometry_inputs' "$tmp/deskew"; then exit 1; fi
python3 - "$tmp" "$NAV2_PARAMS_FILE" <<'PY'
from pathlib import Path
import sys, yaml
for mode in ('deskew', 'fusion', 'mask', 'both'):
    text = (Path(sys.argv[1]) / mode).read_text()
    folder = Path(text.split('runtime configs: ')[1].splitlines()[0])
    nav, rf, ekf = (yaml.safe_load((folder / name).read_text())
                    for name in ('nav2.yaml', 'rf2o.yaml', 'ekf.yaml'))
    topic = '/scan_static' if mode in ('mask', 'both') else '/scan_deskew'
    assert rf['/**']['ros__parameters']['laser_scan_topic'] == topic
    assert nav['amcl']['ros__parameters']['scan_topic'] == topic
    baseline = yaml.safe_load(Path(sys.argv[2]).read_text())
    baseline['amcl']['ros__parameters']['scan_topic'] = topic
    assert nav == baseline  # includes both costmaps and collision_monitor
    p = ekf['ekf_filter_node']['ros__parameters']
    assert p['frequency'] == 50 and p['odom0_differential']
    assert [i for i,x in enumerate(p['odom0_config']) if x] == [0,1,5]
    fusion = mode in ('fusion','both')
    assert p['imu0'] == ('/gyro_corrected' if fusion else '/camera/camera/gyro/sample')
    assert [i for i,x in enumerate(p['imu0_config']) if x] == ([10] if fusion else [11])
    assert p['odom0'] == ('/odom_rf2o_cov' if fusion else '/odom_rf2o')
    assert bool(p.get('smooth_lagged_data')) == fusion
PY
grep -q 'launch scan_deskew:' "$tmp/deskew"
! grep -q 'launch scan_deskew:' "$tmp/plain"
grep -q 'launch nav2:' "$tmp/plain"
grep -q 'use_localization:=True' "$tmp/plain"
printf '    map_file_name: "%s/lab"\n    map_start_pose: [0,0,0]\n' "$tmp" > "$tmp/local.yaml"
if SLAM_PARAMS="$tmp/local.yaml" "$scripts/start_demo_localization.sh" >/dev/null 2>&1; then exit 1; fi
touch "$tmp/lab.posegraph" "$tmp/lab.data"
SLAM_PARAMS="$tmp/local.yaml" "$scripts/start_demo_localization.sh" > "$tmp/local"
grep -q 'launch slam: ros2 launch slam_toolbox localization_launch.py' "$tmp/local"
grep -q 'use_localization:=False' "$tmp/local"
if grep -q ' map:=' "$tmp/local"; then exit 1; fi
"$scripts/start_mapping_deskew.sh" > "$tmp/mapping-deskew"
grep -q 'launch scan_deskew:' "$tmp/mapping-deskew"
grep -q 'launch slam: ros2 launch slam_toolbox online_async_launch.py' "$tmp/mapping-deskew"
grep -q 'use_localization:=False' "$tmp/mapping-deskew"
env -u START_AI "$scripts/start_demo.sh" > "$tmp/mapping-ai"
grep -q 'launch slam: ros2 launch slam_toolbox online_async_launch.py' "$tmp/mapping-ai"
grep -q 'launch demo_manager:' "$tmp/mapping-ai"
grep -q 'launch person_recovery:' "$tmp/mapping-ai"
"$scripts/stop_demo.sh" | grep 'DRY_RUN=1'
[[ ! -f "$RUN_DIR/state.json" ]]
# Use a copy with a stub entry to test the supervisor and error propagation.
cp -r "$scripts" "$tmp/sandbox"
echo 'echo simulated; exit 2' > "$tmp/sandbox/lib/launch_stack.sh"
rc=0
DRY_RUN=0 "$tmp/sandbox/start_demo.sh" --mode amcl --fast || rc=$?
[[ $rc == 2 ]]
"$tmp/sandbox/status_demo.sh" | grep FAILED
grep -q simulated "$LOG_DIR/startup.log"
echo 'demo_state CHECKING; echo simulated' > "$tmp/sandbox/lib/launch_stack.sh"
DRY_RUN=0 "$tmp/sandbox/start_demo.sh" --mode amcl --fast
"$tmp/sandbox/status_demo.sh" | grep READY
echo 'echo stopped' > "$tmp/sandbox/lib/stop.sh"
DRY_RUN=0 "$tmp/sandbox/stop_demo.sh"
"$tmp/sandbox/status_demo.sh" | grep STOPPED
