# Project Progress

- **Last updated**: 2026-12-19 22:46
- **Current phase**: RViz Person Follow guide verified offline
- **Overall status**: In progress

## 1. Current Focus and Next Actions
- [ ] **Primary task**: Investigate intermittent map_server/change_state timeout and RealSense startup warnings.
- [ ] **Secondary task**: Investigate occasional gyro gaps before collecting additional motion data.

## 2. Done and Verified
- [x] `slam_toolbox_rf2o/rviz_person_follow.zh-TW.html` documents desktop launchers, person selection, follow and return home. Chromium passed 8 anchors and 4 demo buttons at 1440 and 390 px. Local file links and bash -n passed. Built optional Qt key bindings in a temporary copy with colcon. No installed plugin changes or vehicle commands.
- [x] Pre-commit checks passed for the current demo and WebUI source directories. Ran demo_script/test/offline.sh, go test -race ./..., go vet ./..., JS syntax checks and git diff --check.
- [x] Overview labels EKF zero-event diagnostics alongside fresh measured odometry. System preserves the raw ERROR and diagnostic values. Node cases, Go race tests and ARM64 build passed.
- [x] Live board Chromium verified Overview measured frequency, raw System ERROR with zero events, and diagnostic details staying expanded. WebUI updated in place, LiDAR PID and AMCL READY state preserved. Backup verified under /root/lidar-releases/20261218-ekf-overview.
- [x] Updated WebUI to select the renamed board scripts. Verified five launch plans and Go dispatcher tests. Rebuilt the ARM64 Go console and C++ Gateway.
- [x] Board isolated ROS test confirmed lifecycle active, transition and unavailable states and diagnostic values over SSE. Live WebUI on domain 99 verified all script actions available.
- [x] Backed up board WebUI in /root/lidar-releases/20261218-webui-names/before-webui.tar and verified archive and deployed manifest.
- [x] Mapping, Localization and AMCL default to the parallel launcher under lib/. Removed modes/, kept CLI shortcuts and dedicated test lidar path. Offline tests, CMake install, Go race test and JS syntax passed.
- [x] Installed ARM64 package and verified live MANIFEST.sha256 on NT98635-Ubuntu. Board WebUI System and Logs passed Chromium checks at 192.168.50.200:8080.
- [x] Fast Localization without AI passed in 20 seconds including slam_toolbox map source, TF, PID and five active Nav2 lifecycle checks. Local ROS tests rejected incorrect map source and inactive Nav2.
- [x] Camera status and restart through console API passed on the board. Launch PID changed 12018 to 12606, RGB/depth 15 Hz, gyro 200 Hz. Stop Stack removed the new camera group.
- [x] Restored AMCL Fast + deskew + AI + keep-out on domain 99 with slam_map_latest.yaml. First attempt timed out on map_server/change_state. Retry READY in 28s, 15/15 PIDs alive, IDLE, no navigation goal, zero velocity. No motion or follow commands sent.
- [x] Built ARM64 C++ Gateway and Go console. QEMU Chromium smoke passed with stub scripts. Local ROS test accepted slam_toolbox and rejected an unrelated map provider.
- [x] NT98635-Ubuntu board backup /root/lidar-releases/20261218-1313/before.tar passed tar -d and sha256sum -c. Original domain 99 Fast AMCL, deskew, keep-out, AI, slam_map_latest.yaml.
- [x] Demo CMake install and offline tests passed, including mocked sequential order, failure propagation and independent PID paths.
- [x] WebUI Go build, go vet, go test -race ./..., JS and Python syntax, and ROS Jazzy C++ Gateway build passed on x86_64.
- [x] Chromium loopback smoke test passed with stub scripts and gateway (AMCL options, failed startup, stop, log source, filtered download and mobile controls).
- [x] Checked WebUI documentation against the installed scripts and tested demo paths. See webui/README.zh-TW.md.
- [x] Original demo_script including test driver archived under slam_toolbox_rf2o/backups (tar -d passed).
- [x] Unified demo launcher and compatibility wrappers passed bash demo_script/test/offline.sh (plans, dry runs, simulated status transitions).
- [x] Fast AMCL demo and RealSense recovery in `97870d7` tested on the robot. Push verified against origin/main.
- [x] Deskew gyro wait, stationary bias and scan duration handling passed a clean ROS 2 Jazzy CMake build and CTest. The deployed build also passed the on-board `test/gating.sh` check.
- [x] Updated node deployed on the vehicle. Repeated turn tests in domain 107 yielded 10 qualifying scans from 7 of 12 turns. Mean scan registration error fell from 17.87 to 10.13 mm. Test processes stopped.

- [x] Offline yaw tests passed at ±80, ±90, ±120 and ±180°/s on a synthetic wall.

- [x] With the operator present, a +0.90 rad/s pulse at 0.281 s delivered duration reached a 76.0°/s peak and 13.25° LiDAR-registered turn. Two qualifying scans improved from 19.92 to 9.46 mm. Test stack stopped.

- [x] Documented the demo data flow, field validation results and six CSVs in [the Scan Deskew work log](work_log/2026-12-17_scan_deskew.md).

## 3. In Progress or Awaiting Verification
- [~] Matching WebUI deployed. Mapping + AI and Mapping + Deskew live bringup remain untested. AMCL + Deskew + AI was READY during the EKF UI deployment.
- [~] Hardware reset untested. MIPI/depth startup warnings cleared during observation. Recheck on cold start. Ultrasonic reports 0.17–0.19 m in front.
- [~] Physical validation at 80–90°/s is pending. Verify sensor continuity and stopping margin before extending the pulse further.
- [~] AMCL pose accuracy during turns requires an independent pose reference. Scan registration results alone cannot establish it.

## 4. Blockers and Key Decisions
- **Integration**: WebUI uses demo_script exclusively. C++ gateway is running on domain 99. ROS demo is READY in AMCL + Deskew + AI at last check. Old directories retained with .before-1313 suffix. Use /nvt_ros2_example/maps and nav2/maps for keep-out. Preserve individual subsystem PID directories and the supervised pids/stack.pids.
- **Decision record**: Keep reverse_order true and gyro_offset_s at zero. The vehicle runs the updated node in `slam_toolbox_rf2o/scan_deskew/`.
- **Current blocker**: Intermittent sensor gaps blocked some trials. AMCL accuracy validation requires independent ground truth.
