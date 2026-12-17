# Project Progress

- **Last updated**: 2026-12-17 11:42
- **Current phase**: SLAM Toolbox / RF2O — Deskew field validation
- **Overall status**: In progress

## 1. Current Focus and Next Actions
- [ ] **Primary task**: Validate AMCL pose accuracy during turns against an independent pose reference.
- [ ] **Secondary task**: Investigate occasional gyro gaps before collecting additional motion data.

## 2. Done and Verified
- [x] Fast AMCL demo and RealSense recovery in `97870d7` tested on the robot. Push verified against origin/main.
- [x] Deskew gyro wait, stationary bias and scan duration handling passed a clean ROS 2 Jazzy CMake build and CTest. The deployed build also passed the on-board `test/gating.sh` check.
- [x] Updated node deployed on the vehicle. Repeated turn tests in domain 107 yielded 10 qualifying scans from 7 of 12 turns. Mean scan registration error fell from 17.87 to 10.13 mm. Test processes stopped.

- [x] Offline yaw tests passed at ±80, ±90, ±120 and ±180°/s on a synthetic wall.

- [x] With the operator present, a +0.90 rad/s pulse at 0.281 s delivered duration reached a 76.0°/s peak and 13.25° LiDAR-registered turn. Two qualifying scans improved from 19.92 to 9.46 mm. Test stack stopped.

- [x] Documented the demo data flow, field validation results and six CSVs in [the Scan Deskew work log](work_log/2026-12-17_scan_deskew.md).

## 3. In Progress or Awaiting Verification
- [~] Physical validation at 80–90°/s is pending. Verify sensor continuity and stopping margin before extending the pulse further.
- [~] AMCL pose accuracy during turns requires an independent pose reference. Scan registration results alone cannot establish it.

## 4. Blockers and Key Decisions
- **Decision record**: Keep reverse_order true and gyro_offset_s at zero. The vehicle runs the updated node in `slam_toolbox_rf2o/scan_deskew/`.
- **Current blocker**: Intermittent sensor gaps blocked some trials. AMCL accuracy validation requires independent ground truth.
