# Scan Deskew 工作紀錄

- 日期 2026-12-17（台北時間）
- 平台為 RPLIDAR S2 DenseBoost、RealSense D456、ROS 2 Jazzy
- 車上安裝路徑為 `/nvt_ros2_example/scan_deskew`
- 實車測試在 ROS domain 107 進行，關閉跟隨功能。測試結束後小車已停穩，測試程序已關閉。

## 在 Demo 流程中的角色

`scan_deskew_node` 是雷射掃描的前處理節點。小車轉向時，一圈約 100 ms 的掃描會跨過多個車身角度。節點利用 D456 的 Gyro，把各點換算到同一圈的中間時刻，減少牆面彎曲和重影，再把補償後的掃描交給里程計、定位或建圖。Nav2 的 costmap 和碰撞監控直接接收原始掃描。

```mermaid
flowchart TD
    lidar["RPLIDAR S2 · /scan"] --> deskew["scan_deskew_node<br/>把每束雷射校正到掃描中點"]
    gyro["RealSense D456 · Gyro"] --> deskew
    deskew --> corrected["/scan_deskew"]
    corrected --> rf2o["RF2O 雷射里程計"]
    rf2o --> ekf["EKF · odom → base_footprint"]
    gyro --> ekf
    corrected --> amcl["AMCL · 固定地圖定位"]
    staticmap["既有靜態地圖"] --> amcl
    deskew --> mapping["/scan_mapping"] --> slam["SLAM Toolbox · 建圖"]
    amcl --> tf["map → odom"]
    slam --> tf
    tf --> nav["Nav2 · 導航與避障"]
    ekf --> nav
    lidar -->|"原始掃描"| safety["Costmap / Collision Monitor"] --> nav
```

固定地圖和建圖是兩種啟動模式，分別由 AMCL 或 SLAM Toolbox 提供 `map → odom`。Gyro 覆蓋不足時，`/scan_deskew` 會暫用原始掃描，該圈會跳過 `/scan_mapping`。

## 實作與部署

| Git commit | 內容 |
|---|---|
| [`97870d7`](https://github.com/KomugiChiu/rplidar_s2_sample/commit/97870d7) | 新增 Scan Deskew、建圖入口及固定地圖快速啟動入口。啟動後檢查 topic、TF 與 PID。 |
| [`5c14083`](https://github.com/KomugiChiu/rplidar_s2_sample/commit/5c14083) | Gyro 緩衝、靜止偏差估算、異常掃描週期修正與單元測試。 |

節點依雷射點的採樣時間積分 Gyro 的 yaw 角速度，把每個點投影到同一圈掃描的中點。D456 的光學座標負 Y 軸對應本車雷射的正 Z 軸，S2 的 ROS 掃描陣列採反向時間順序。這版補償平面旋轉。

- **固定地圖**用 `start_demo_static_fast_deskew.sh`。RF2O 和 AMCL 訂閱 `/scan_deskew`，costmap 及 collision monitor 使用原始 `/scan`。
- **建圖**用 `start_mapping_deskew.sh`。RF2O 訂閱 `/scan_deskew`，SLAM Toolbox 訂閱 `/scan_mapping`。高於 120°/s 時暫停發布建圖掃描，里程計仍有掃描輸入。
- Gyro 晚到時最多等待 30 ms。積分遇到超過 25 ms 的缺口會退回原始掃描，並暫停發布該圈的 `/scan_mapping`。
- 從至少 2 秒的穩定場景與低雜訊角速度估算靜止偏差。實車觀察約 0.003 rad/s。
- 名目掃描週期為 0.1 s。掃描時間偏離參考值超過 20% 時，以近期正常圈數的中位數修正。
- 實車確認 `reverse_order: true`。各批最佳時間偏移約 0 至 +6 ms，收益小且隨樣本變動，保留 `gyro_offset_s: 0.0`。

部署與重現指令見 [scan_deskew README](../slam_toolbox_rf2o/scan_deskew/README.md)。目前跨工作階段的狀態見 [PROGRESS.md](../PROGRESS.md)。

## 驗證結果

ROS 2 Jazzy 重新編譯、CTest 及車上隔離 ROS 測試通過。先前完整固定地圖 demo 驗證為 15/15 PID、13/13 topic，穩態抽查 198/198 圈的時間戳可查到 TF。

| 實車批次 | 有效掃描 | 原始誤差 | Deskew 誤差 | 降幅 |
|---|---:|---:|---:|---:|
| 新版首次有效轉動，最高約 62°/s | 12 圈 | 11.50 mm | 9.01 mm | 21.6% |
| 首輪高速，最高 73.2°/s，只統計超過 50°/s 的圈數 | 3 圈 | 19.06 mm | 9.87 mm | 48.2% |
| 重複高速，最高 75.0°/s，12 次左右轉向中 7 次達標 | 10 圈 | 17.87 mm | 10.13 mm | 43.3% |
| 延長脈衝，最高 76.0°/s，只統計超過 50°/s 的圈數 | 2 圈 | 19.92 mm | 9.46 mm | 52.5% |

誤差是以靜止雷射資料為參考，對同一圈的原始與補償輸出做配準，再比較點到牆面的截斷均方根誤差。重複高速批次的 7 次達標轉向和 10 圈掃描均有改善。改用各次轉向前的掃描當參考，合計改善 42.8%。AMCL 定位誤差仍需要獨立姿態參考來量測。

在同一個 +0.90 rad/s 指令值下，實際脈衝由 0.197 s 增至 0.281 s，峰值從 63.8°/s 增至 76.0°/s，雷射量到的轉角從 9.5° 增至 13.25°。較長脈衝送出零速後仍多轉約 4°。部分嘗試因近物或感測器資料缺口在轉向前中止。

離線合成直牆測試已涵蓋左右 80、90、120、180°/s。90°/s 的誤差約從 50–54 mm 降至 1.3 mm。80–90°/s 區間仍待實車驗證。

## 附件

- [第一輪方向與時間偏移分析](scan_deskew_data/deskew_calibration_20261217.csv)
- [新版實車配準結果](scan_deskew_data/deskew_20261217_v2.csv)
- [首輪高速與時間偏移掃描](scan_deskew_data/deskew_high_20261217.csv)
- [重複測試，每次轉向](scan_deskew_data/deskew_repeat_turns.csv)
- [重複測試，每圈高速掃描](scan_deskew_data/deskew_repeat_scans.csv)
- [延長脈衝的兩圈高速掃描](scan_deskew_data/dsk6_g-results.csv)
