# Project Progress

- **Last updated**: 2026-12-17 10:38
- **Current phase**: SLAM Toolbox / RF2O — Deskew field validation
- **Overall status**: In progress

## 1. Current Focus and Next Actions
- [ ] **Primary task**: Validate AMCL pose accuracy during turns against an independent pose reference.
- [ ] **Secondary task**: Investigate occasional gyro gaps before collecting additional motion data.

## 2. Done and Verified
- [x] Fast AMCL demo and RealSense recovery in `97870d7` tested on the robot. Push verified against origin/main.
- [x] Deskew gyro wait, stationary bias and scan duration handling passed a clean ROS 2 Jazzy CMake build and CTest. The deployed build also passed the on-board `test/gating.sh` check.
- [x] Updated node deployed on the vehicle. Repeated turn tests in domain 107 yielded 10 qualifying scans from 7 of 12 turns. Mean scan registration error fell from 17.87 to 10.13 mm. Test processes stopped.

## 3. In Progress or Awaiting Verification
- [~] AMCL pose accuracy during turns requires an independent pose reference. Scan registration results alone cannot establish it.

## 4. Blockers and Key Decisions
- **Decision record**: Keep reverse_order true and gyro_offset_s at zero. The vehicle runs the updated node in `slam_toolbox_rf2o/scan_deskew/`.
- **Current blocker**: AMCL accuracy validation requires independent ground truth.
