# Project Progress

- **Last updated**: 2026-12-20 17:21
- **Current phase**: Integrated C++ AMCL odometry verified offline, awaiting vehicle tests
- **Overall status**: In progress

## 1. Current Focus and Next Actions
- [ ] **Primary task**: Verify live TF, gyro, RF2O and AI frames, then compare AMCL deskew with --odom-fusion and --person-mask on the vehicle.
- [ ] **Secondary task**: Investigate gyro gaps, intermittent map_server/change_state timeout and RealSense startup warnings.

## 2. Done and Verified
- [x] record_amcl_bag.sh installed and tested with offline.sh and localhost Jazzy amcl_bag_ros.py. MCAP baseline, missing inputs and full feature runs passed readback, retained map/TF, SIGINT and timed stop checks. Vehicle A/B bags pending.
- [x] start_demo_amcl_deskew_for_testing.sh enables AMCL, Deskew, AI, odometry fusion and person masking. CMake install, installed --plan and demo_script/test/offline.sh passed. Standard launcher defaults unchanged.
- [x] Reviewed scan_deskew.zh-TW.png and odom_input.zh-TW.png in slam_toolbox_rf2o against C++ defaults and checked both PNGs at 2880 × 2320. Illustrations are schematic.
- [x] C++ scan_deskew includes RF2O covariance floors and person masking via static TF. CTest, demo_script/test/offline.sh, odometry_ros.py and gating.sh passed on localhost Jazzy. Reviewed ros2_amcl_cpp_flow.zh-TW.png (3280 × 2920) with one shaded scan_deskew group and external RF2O.
- [x] i5-1335U replay in slam_toolbox_rf2o/artifacts/odom_cpu_20261220.csv. Two paired comparisons, each 3 × 9 s, recorded scan/gyro, reconstructed RF2O and one simulated person at 15 Hz. Python to C++ 18.15% to 13.85% of one core, 433/433 common ranges matched. Separate C++ features off vs on 13.71% to 15.52%.
- [x] artifacts/amcl-odometry-cpp-arm64-20261220.tar.gz passed QEMU dynamic link check, plan, dry run, SHA256 and extracted manifest. Vehicle AI C++ introspection and static TF still need runtime verification.
- [x] Isolated Jazzy 3.8.4 EKF replay, same 12 short turns repeated three times, reconstructed RF2O delivery with +35 ms delay. Mean absolute difference vs pre/post LiDAR 0.139° baseline to 0.034° fusion, 24/36 smaller. No AI in replay. CSV in /home/user/Downloads/komugi/work_log/ekf_replay_20261219.csv.
- [x] Offline RF2O replay of 12 short turns (Dec 17 dsk4_a/b). Mean absolute differences vs pre/post raw LiDAR registration (3 scans per side) were 0.321° raw, 0.022° deskewed, 0.180° gyro and 0.035° gyro after startup bias removal. Sensor agreement only, no EKF or ground-truth accuracy claim.
- [x] Checked Jazzy angular update masks with Python, both Oct 13 D456 bag TFs and the demo camera mount. Optical -Y maps to chassis yaw. The current optical Z selection maps to roll.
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
- [~] No deployment or vehicle commands. SSH to 192.168.50.200 returned No route to host. Check CPU, stationary person crossings, 5 m, 90° and return drift with independent references. WebUI/default launch unchanged.
- [~] Matching WebUI deployed. Mapping + AI and Mapping + Deskew live bringup remain untested. AMCL + Deskew + AI was READY during the EKF UI deployment.
- [~] Hardware reset untested. MIPI/depth startup warnings cleared during observation. Recheck on cold start. Ultrasonic reports 0.17–0.19 m in front.
- [~] Physical validation at 80–90°/s is pending. Verify sensor continuity and stopping margin before extending the pulse further.
- [~] AMCL pose accuracy during turns requires an independent pose reference. Scan registration results alone cannot establish it.

## 4. Blockers and Key Decisions
- **Integration**: WebUI uses demo_script exclusively. C++ gateway is running on domain 99. ROS demo is READY in AMCL + Deskew + AI at last check. Old directories retained with .before-1313 suffix. Use /nvt_ros2_example/maps and nav2/maps for keep-out. Preserve individual subsystem PID directories and the supervised pids/stack.pids.
- **Decision record**: Keep reverse_order true and gyro_offset_s at zero. The vehicle runs the updated node in `slam_toolbox_rf2o/scan_deskew/`.
- **Current blocker**: Intermittent sensor gaps blocked some trials. AMCL accuracy validation requires independent ground truth.
