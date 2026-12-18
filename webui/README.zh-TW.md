# Robot Console 操作與部署

## 安裝

1. 建置 [demo_script_bringup](../slam_toolbox_rf2o/demo_script/README.zh-TW.md)，將安裝目錄內的全部內容放到板子的 `/nvt_ros2_example/demo_script/`，保留 `lib/`、`check_demo_ready.py` 和原有入口。只複製單一啟動腳本會導致 Start Stack 無法使用。
2. 更新 WebUI 並重啟。Go 1.22 以上可透過啟動腳本自動建置 Server。C++ Gateway 必須另外編譯部署，詳見 [英文建置說明](README.md#build)。Python Gateway 需要 ROS 2 Jazzy 與相依的訊息套件。兩個 Gateway 都已新增 Deskew 監控。
3. 在板子擇一執行以下指令，再開啟 `http://<board-ip>:8080/#system`。只在可信任且隔離的網路使用，服務沒有登入驗證。網頁 E-STOP 是軟體控制，手動駕駛直接送出速度命令。

```bash
cd /root/rplidar_s2_sample/webui
./start_console_py.sh
# 或使用已部署新版 C++ Gateway 的 ./start_console.sh
```

| 變數 | 預設值 | 用途 |
|---|---|---|
| STACK_DIR | /nvt_ros2_example/demo_script | 啟動腳本根目錄。systemd 使用 -stack-dir |
| DEMO_RUN_DIR | /tmp/demo_script | WebUI 讀取的執行目錄，對應 CLI 的 RUN_DIR |
| MAP_DIR | /nvt_ros2_example/maps | AMCL 地圖清單與 Save map 的輸出目錄 |
| NAV2_DIR | /nvt_ros2_example/nav2 | Nav2 安裝目錄，禁入區放在 maps/ |
| ROS_DOMAIN_ID | 99 | Gateway 與 Demo 使用相同網域 |

升級前核對地圖、posegraph 與禁入區檔案。舊 WebUI 放在舊 stack 目錄下的 maps/，新版不會自動搬移或覆寫它們。變更 MAP_DIR 時，另行核對定位 YAML 的 map_file_name。

## System

System 會依模式呼叫 `start_demo.sh`、`start_mapping_deskew.sh`、`start_demo_localization.sh`、`start_demo_amcl.sh` 或 `start_demo_amcl_deskew.sh`。生命週期查詢逾時或服務不可用時，畫面會顯示查詢狀態。EKF 診斷的原始訊息、頻率和計數可在 System → /diagnostics 展開查看。

三種模式預設並行啟動。勾選 Mapping 和 AI 即可啟動動態建圖 Demo。

| 模式 | 用途 | WebUI 預設 |
|---|---|---|
| Mapping | 動態建圖，可搭配 Scan deskew | AI 開啟，可手動關閉 |
| Localization | 讀取 slam_toolbox 設定中的 .posegraph 與 .data | AI 開啟，停用 Deskew |
| AMCL | 選取 YAML 靜態地圖，影像檔需存在 | AI 開啟，可選 Deskew |

所有模式的 Keep-out 預設開啟。確認狀態列的 ROS domain、模式及地圖名稱後按 **Start Stack**。AI 啟動後仍需另行發出跟隨指令。建圖完成請先儲存地圖，再按 **Stop Stack**。關閉瀏覽器不會停止機器人。切換模式前應停止原有流程。

- **STARTING / CHECKING** 表示正在啟動或做 Fast 最終檢查。執行腳本期間按鈕鎖定，WebUI 四分鐘後會送出 SIGTERM。
- **STARTED** 表示循序啟動腳本執行成功。**READY** 表示 Fast 已通過啟動時的 PID、Topic 與 TF 檢查。
- **DEGRADED** 表示必要程序、PID、Gateway 或 Deskew 資料異常。請比對 Processes、PID files、Nav2 lifecycle、Scan 頻率及 Logs。
- **FAILED** 時可能仍有程序存活。尤其 Fast 回傳 2 會保留程序，先查看 startup.log 並停止後再重試。
- **UNMANAGED** 表示找到 ROS 程序但缺少對應的活動狀態。確認程序歸屬再操作。**STOPPING / STOPPED** 分別代表停止中及已停止。

System 會列出 /scan、/scan_deskew 和 /scan_mapping。Python 版對後兩者抽樣，數值可能延遲約 15 秒。地圖顯示及避障保留原始 /scan。陀螺儀資料不足時，/scan_deskew 仍可能送出原始掃描。System 會在最近收到對應警告時提示，請同時查看 scan_deskew.log。高速旋轉超過門檻時 /scan_mapping 也會暫停。狀態燈無法證明定位精度。

## Logs

來源包括 /rosout、/debug_log、Gateway 部分錯誤訊息與以下路徑。

| 路徑 | 用途 |
|---|---|
| /tmp/demo_script/logs/*.log | 新版啟動、停止與各程序的輸出 |
| /tmp/demo_script/*.log | 舊 Demo |
| /tmp/slam_toolbox_only/logs/*.log | 舊模組 LiDAR、SLAM、TF |
| /tmp/rf2o_only/logs/*.log | RF2O |
| /tmp/slam_toolbox_rf2o_ekf/logs/*.log | RealSense 與 EKF |
| /tmp/raspybot_nav2/logs/*.log | Nav2 與底盤 |

每 3 秒搜尋檔案，每 700 ms 讀取新增內容。啟動 Console 時只讀既有檔案最後 32 KiB。來源下拉選單可選完整路徑，另可依等級、模組、文字或正規表示式篩選。Pause 暫停畫面，背景仍收資料。

**Download all** 匯出伺服器目前保留且已過濾雜訊的資料。**Download filtered** 匯出瀏覽器緩衝區內符合條件的資料。需要完整原始內容時，請在再次啟動前保留板子上的 log 檔。曾啟動過的模組可能留下舊檔，請核對時間與本次 startup.log。

直接受 Demo 管理的程序記錄在 `pids/stack.pids`。循序啟動的子模組沿用各自的 PID 檔。WebUI 也讀取舊版 ai_pids。主控台本身的 log 在 `/tmp/robot_console/console.log`。

## RealSense Recovery 與快速定位

System 的 **Check camera** 會讀取程序與 PID 所有權，不會重啟。先停車並停止導航與跟隨，確認無人依賴相機和 IMU，再使用 **Restart camera**。一般重啟失敗時可選 **Hardware reset**，以 initial_reset 要求硬體重置。兩者都會暫時中斷影像和陀螺儀。查看輸出、realsense.log、Color / Depth / Gyro 頻率及 PID。啟動、停止和相機操作共用 control.lock。

Localization 啟動時，會使用 slam_toolbox 既有 posegraph，與 Nav2 同時啟動。就緒檢查會核對地圖發布者，避免其他地圖來源被當成定位成功。
