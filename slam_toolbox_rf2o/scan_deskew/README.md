# S2 + D456 建圖測試

車上安裝路徑為 `/nvt_ros2_example/scan_deskew`。在已載入 Jazzy 的目標平台可用以下方式建置。

```bash
cmake -S scan_deskew -B /tmp/deskew-build -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX=/nvt_ros2_example/scan_deskew
cmake --build /tmp/deskew-build -j1
ctest --test-dir /tmp/deskew-build --output-on-failure
bash scan_deskew/test/gating.sh /tmp/deskew-build/scan_deskew_node
cmake --install /tmp/deskew-build
install -m755 demo_script/scripts/start_mapping_deskew.sh /nvt_ros2_example/demo_script/
```

先保存使用中的地圖並停止原本建圖。新入口沿用 demo 的啟停、Nav2 與底盤流程。啟動不會自動送出導航目標。
可用 `DRY_RUN=1 ./start_mapping_deskew.sh` 先在臨時目錄產生設定檔。

```bash
cd /nvt_ros2_example/demo_script
./start_mapping_deskew.sh
# 建圖完成後
./record_map.sh deskew_trial
./stop_demo.sh
```

- RF2O 使用 /scan_deskew，SLAM 使用 /scan_mapping，Nav2 原始 /scan 不變。原版 ./start_mapping.sh 仍可單獨使用。
- 只針對本車水平朝前的 D456，camera_gyro_optical_frame 的 -Y 對應 laser 的 +Z。S2 DenseBoost、inverted=false 預設陣列末端先採樣。換安裝方向或驅動要重新核對。
- 依時間戳積分 yaw，將點投影到掃描中間時刻，保留原角度間距，空格為 inf，重疊取近點。無平移或俯仰補償。原始 scan 的起始時間、逆序與 IMU 延遲仍需以動態錄製驗證。
- 超過 120 度/秒時仍傳補償資料給 RF2O。Gyro 涵蓋不足或掃描內有超過 25 ms 的取樣缺口時，RF2O 收到原始點位和非零 `time_increment`，時間戳仍取掃描中點。兩者都停止送入 SLAM，下一圈符合條件即恢復。持續缺資料請查 /tmp/demo_script/scan_deskew.log 和 /camera/camera/gyro/sample。
- 快轉後如果看到重影，可對相同 rosbag 比較原始與修正的牆線。調整 config/deskew.yaml 的 reverse_order、gyro_offset_s 前先檢查量測時間。此入口也調整建圖門檻與 EKF 頻率，單測補償效果時請固定其餘參數。

## 固定地圖與 AMCL

在車上執行 `/nvt_ros2_example/demo_script/start_demo_amcl_deskew.sh`。
此入口需要同版本的 `start_demo.sh` 和 `check_demo_ready.py`。
可指定 `MAP_FILE`、`READY_TIMEOUT`、`START_AI=0` 或 `DRY_RUN=1`。
正常停止使用同目錄的 `stop_demo.sh`。

這個模式將 RF2O 和 AMCL 都接到持續發布的 /scan_deskew，保留 costmap 和 collision_monitor 的 /scan。
/scan_mapping 的高速暫停機制只用於建圖。若 IMU 時間覆蓋不足，/scan_deskew 會暫時輸出原始掃描。
啟動檢查只計入 time_increment 等於零的補償輸出，並檢查兩個訂閱端與掃描時刻的 TF。
EKF 設為 50 Hz。執行時設定放在 /tmp/static-deskew.*，不修改既有地圖和 YAML。

## Gyro 同步和偏差校正

- `max_gyro_wait_ms: 60` 允許晚到的 Gyro 補齊掃描末端。等待使用單調時鐘，不阻塞訂閱。當排隊超過兩圈即處理最舊一圈。積分仍拒絕超過 25 ms 的內部缺口。
- `auto_bias: true` 使用至少 2 秒的穩定場景和低雜訊角速度估算偏差。每次啟動重新學習，首次成功前偏差為零，後續用 0.2 權重更新。極慢速旋轉且視野不變時可能誤判靜止，可設為 false。
- `nominal_scan_s: 0.1` 用於 10 Hz S2。以 time_increment × (點數 − 1) 為掃描時長，偏離參考值超過 20% 時使用中位數取代。啟動前五筆有效值以 nominal_scan_s 作為參考，之後採最近 21 筆有效值。改雷射轉速時也應更新 nominal_scan_s。此方法不修正起始時間戳誤差。
- 每 100 圈記錄等待、修正和退回原始掃描的累計次數及偏差（rad/s）。waited 表示曾等待，非遺失次數。對應檔案為 /tmp/demo_script/scan_deskew.log。
