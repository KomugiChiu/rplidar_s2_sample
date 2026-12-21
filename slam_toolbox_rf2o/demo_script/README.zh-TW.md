[English](README.md) | 繁體中文

# demo_script

## 快速定位

使用 `./start_demo.sh --mode localization` 或 `./start_demo_localization.sh`。啟動前確認 SLAM_PARAMS 設定的 .posegraph 與 .data 存在。Fast 並行啟動 slam_toolbox 和 Nav2，停用 Nav2 內建定位，最後檢查 PID、感測器、地圖、TF、Nav2 核心節點 active 狀態和 /map 的 slam_toolbox 發布者。加上 --no-ai 可單獨驗證導航。

## 統一入口

在板子的 `/nvt_ros2_example/demo_script` 執行。舊腳本會將參數交給同一個入口。
無參數啟動動態建圖加 AI。WebUI 選取 Mapping 並勾選 AI 可啟動同一流程。明確指定 mapping 時預設關閉 AI，其他模式預設開啟。
可用 `--ai`、`--no-ai`、`--keepout` 或 `--no-keepout` 明確指定。
Mapping、Localization、AMCL 先等相機與陀螺儀就緒，再並行啟動其餘節點。既有 --fast 參數和含 fast 的快捷入口仍可使用。Localization 讀取 posegraph，不接受 Deskew。
`--plan` 只印出模式與功能，不會啟動程序。切換模式前請先停止。
`status_demo.sh` 顯示上次腳本寫入的狀態，現況請另查 WebUI。

```bash
./start_demo.sh --mode mapping --deskew --plan
./start_demo.sh --mode mapping --deskew
./record_map.sh slam_map_latest
./stop_demo.sh
./start_demo.sh --mode amcl --deskew --ai --map /nvt_ros2_example/maps/slam_map_latest.yaml
./status_demo.sh
./stop_demo.sh
```

地圖預設存到 `/nvt_ros2_example/maps`，可透過 `MAP_DIR` 修改。

| Shortcut | start_demo.sh |
|---|---|
| start_mapping.sh | --mode mapping --no-ai |
| start_mapping_deskew.sh | --mode mapping --deskew --no-ai |
| start_demo_localization.sh | --mode localization |
| start_demo_amcl.sh | --mode amcl |
| start_demo_amcl_deskew.sh | --mode amcl --deskew |
| start_demo_amcl_deskew_for_testing.sh | --mode amcl --deskew --ai --odom-fusion --person-mask |

## 靜態地圖里程計實驗

[ROS 2 節點流程](../ros2_amcl_cpp_flow.zh-TW.png) · [掃描旋轉補償](../scan_deskew.zh-TW.png) · [里程計輸入處理](../odom_input.zh-TW.png)

在原始碼目錄 `slam_toolbox_rf2o` 執行 `/usr/bin/python3 tools/render_amcl_diagrams.py` 可重新產生三張圖。需要 `python3-cairo` 和 `fonts-noto-cjk`。

兩個選項都只適用於 AMCL，會自動開啟 Deskew。預設與 WebUI 仍沿用原本的設定。
在目標平台重新建置並安裝同一版的 `scan_deskew` 和 `demo_script`。兩項功能都在 C++ 節點內執行。
人體過濾需板上 AI 的 PersonInfoArray 訊息套件（含 C++ introspection）和相機到雷射的靜態 TF。
在 `/nvt_ros2_example/demo_script` 選一行啟動，換組前執行 `./stop_demo.sh`。

```bash
./start_demo.sh --mode amcl --deskew --ai                  # 對照組及切回原版
./start_demo.sh --mode amcl --odom-fusion --ai             # 單測 EKF
./start_demo_amcl_deskew_for_testing.sh                   # 一次開啟完整測試組
```

加 `--plan` 只檢視選項。設 `DRY_RUN=1` 可查看暫存 YAML 與程序清單。
啟動後保持車身靜止，等待 `READY`。檢查失敗時保留程序和日誌供排查。

### 車機啟動與關閉

- 相機先以 200 Hz 啟動陀螺儀。以 root 啟動時相機用一般排程、nice 值調低 4。等相機回報啟動且光學 Y 軸資料連續 0.5 秒後再啟動其他元件。若預熱期間相機程序群組已結束，留存 `realsense.first.log` 並重試一次。若相機仍存活但逾時，請先查日誌再停止。
- Deskew 模式在啟動雷射前再次確認 IMU 連續性，AMCL 同時確認靜態地圖。每次預熱最多等 25 秒，另計後續的 READY_TIMEOUT。車上 YAML 允許等 60 ms 補齊晚到資料，積分仍拒絕超過 25 ms 的內部缺口。
- 請使用相同 ROS 網域及 `./stop_demo.sh`。先停跟隨與底盤，再依序關閉導航、定位和禁行區的生命週期。禁行區改成三個獨立程序，請同步更新 nav2_1028、demo_script、scan_deskew 設定及 WebUI console。舊版 WebUI 只辨識容器。
- 隔離靜態測試請用獨立 RUN_DIR、ROS_DOMAIN_ID、`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 和 `START_DRIVER=false`。停止時保留相同環境，設定 `DEMO_SCOPED_STOP=1` 僅清理本次受管程序。

### 錄製 AMCL 對照實驗

車上安裝同版 demo_script、scan_deskew、ROS 2 Jazzy 的 ros2bag、MCAP 外掛及 AI 訊息套件。
在 `/nvt_ros2_example/demo_script` 執行下列步驟。兩組都開 AI，固定地圖、起點、初始朝向與路線。
每次啟動後靜止等待 `READY`，再開始錄製。若另開終端，沿用相同的 `ROS_DOMAIN_ID`（預設 99）與 `RUN_DIR`。

```bash
# A 組，原本的 Deskew
./start_demo_amcl_deskew.sh --ai
./record_amcl_bag.sh --label A_route_01
# 按 Ctrl+C 並等錄製結束後再停 demo
./stop_demo.sh

# B 組，額外開啟里程計融合與人體過濾
./start_demo_amcl_deskew_for_testing.sh
./record_amcl_bag.sh --label B_route_01
# 按 Ctrl+C 並等錄製結束後再停 demo
./stop_demo.sh
```

- `--plan` 列出 Topic。`--seconds 120` 從啟動錄製程序計時，包含探索時間。省略時用 Ctrl+C 結束。
  `--output /mnt/usb/amcl_bags` 可指定父目錄。預設使用 MCAP，若已安裝 SQLite3 外掛也可用 `--storage sqlite3`。
- 腳本只錄製，沒有控制車輛的功能。確認終端顯示已訂閱雷射、IMU、里程計和 TF，再留 10 秒靜止資料。
  建議分段錄製原地行人穿越、已量距直線 5 m、左右各 90° 和回到起點，每段結束靜止 10 秒。每組重複三次。
  記下測試段落、實測距離、朝向與回到起點的偏差。若要分離兩項新功能的影響，可另錄只加 `--odom-fusion` 的組別。
- 錄製原始與處理後的掃描、陀螺儀、RF2O、EKF、AMCL 位姿、地圖、TF、人體位置及可用的速度指令、
  超音波和診斷資料。未訂閱 RGB 或深度影像。地圖、軌跡和人物追蹤資料可能敏感，分享前請確認範圍。
- 依 `state.json` 判斷必要 Topic。每次建立新的 `~/amcl_bags/時間_功能_標籤/`，請保留並傳送整個資料夾，
  包含 `trial.json`、`qos.yaml`、`bag/metadata.yaml` 和資料檔。若顯示 `Missing or empty`，請先檢查列出的 Topic。
  即使皆有訊息，仍須檢查頻率、時間差與 TF 內容。若剩餘空間低於 256 MiB，錄製會提早停止。
- 可由錄檔比對靜止漂移、軌跡連續性、雷射過濾比例和地圖修正量。AMCL 與 RF2O 使用同一顆雷射，
  量測絕對定位誤差仍需獨立參考。請勿在接通底盤的 ROS 網域直接回放含 `/cmd_vel` 的錄檔。

### 轉向與位移

- `--odom-fusion` 可搭配 `--no-ai`。Deskew 用至少 2 秒的靜止資料估計偏差。
  間隔超過 25 ms 重新累計靜止時間，超過 1 秒則捨棄舊校正。完成前僅用 RF2O。
- `/gyro_corrected` 保留相機光學座標系。EKF 選取角速度 Y，透過 TF 轉換為車身轉向。
  啟動檢查會核對光學負 Y 與車身正 Z 的方向。校正後 Y 軸的標準差參數
  `gyro_stddev_rad_s` 預設為 0.010 rad/s，覆寫相機該軸的原始變異數。
- `scan_deskew_node` 保留 `/odom_rf2o`，將位姿標準差下限設為 X/Y 各 0.02 m、
  yaw 0.05 rad 後發布至 `/odom_rf2o_cov`。這些是待實車調整的起始值。
  EKF 仍取位姿差分，保留 0.5 秒歷史以處理晚到的量測。AMCL 繼續提供 map → odom。

### 人體過濾

- `--person-mask` 可單獨搭配 `--ai`。以最接近掃描時間的 `/person_infos` 為準，
  只接受時間差不超過 100 ms、追蹤中、信心值至少 0.5、光學深度 0.35–5 m 的人。
  請先核對 `ai_human_detection` 到 `laser` 的安裝偏移。
- 將人體位置轉到雷射座標系，移除平面半徑 0.30 m 內的回波。站著不動的人也可能被移除。
  沒有有效偵測、缺 TF、Deskew 退回原始掃描、移除超過 25% 有效點或剩不到 80 點時，
  完整轉發該圈。`/scan_static` 只供 RF2O 和 AMCL 使用。避障與碰撞監控保留 `/scan`。
- 查看 `/tmp/demo_script/logs/scan_deskew.log` 的 `masked`、`points_removed` 和
  `over_limit`。啟動成功只代表訊息與 TF 就緒，仍需檢查有人通過時的過濾效果。

### 驗證

在專案目錄執行 `bash demo_script/test/offline.sh` 檢查模式與 YAML。
載入 Jazzy 和 AI 訊息環境後，用 `python3 demo_script/test/odometry_ros.py "$DESKEW_DIR/lib/scan_deskew/scan_deskew_node"`
在本機隔離網域 181 測試合成輸入。實車請在相同地圖、起點和 AI 設定下，分組記錄
靜止時有人走過的漂移、直行 5 m 的距離差、左右 90° 的轉角差、回到起點的偏差及 CPU。
用地面標記或其他獨立量測核對位置，並分開評估 odom 和 map 座標。

## 固定地圖快速啟動

新增 `scripts/start_demo_amcl.sh`，使用固定 YAML 地圖＋AMCL。
直接啟動 LiDAR／靜態 TF、RF2O、RealSense／EKF、Nav2／底盤、AI、
recovery 與 demo_manager，中間不等待 topic／TF，也不加入固定啟動 sleep。
所有啟動命令送出後，才由 `check_demo_ready.py` 在共同期限內（預設 60 秒）
確認感測器與 AI 的實際訊息、已載入的 `/map`，以及雷射時間點的
`map → base_link／laser` TF。此流程不呼叫開始跟隨服務，也不發送速度。
`/cmd_vel`、`/demo/state` 等事件／控制 topic 不要求持續有資料。

```bash
MAP_FILE=/nvt_ros2_example/maps/slam_map_latest.yaml ./start_demo_amcl.sh
START_AI=0 READY_TIMEOUT=90 ./start_demo_amcl.sh
DRY_RUN=1 ./start_demo_amcl.sh  # 檢查輸入檔並列出啟動命令
./stop_demo.sh
```

預設使用 `nav2_params_amcl.yaml`，可用 `NAV2_PARAMS_FILE` 覆寫。
RealSense 使用隔離的系統 ROS 環境，避免 AI／vendor overlay 選到缺少相容
librealsense 的相機版本；如需改用其他相容安裝，可設定 `REALSENSE_SETUP`。
RF2O 必須包含本專案的 `rf2o_laser_tf_retry.patch`，才能在靜態 TF 尚未
到達時重試；AMCL 需要正確初始位置（參數或 RViz 2D Pose Estimate）。
最後檢查失敗會回傳 exit code 2，保留程序供查看日誌，重試前先停止。
全部程序群組記錄在既有 demo PID 檔，沿用 `stop_demo.sh` 即可停止。
部署時需一起複製新 shell script 與 `check_demo_ready.py`；原有入口保留原本等待行為。

啟動入口：

```text
start_demo.sh                mapping 模式 + AI
start_demo_localization.sh   slam_toolbox localization 模式 + AI
start_demo_amcl.sh           固定地圖 + AMCL + AI
start_demo_amcl_deskew.sh    固定地圖 + AMCL + deskew + AI
start_mapping.sh             mapping 模式，不含 AI
```

`start_demo.sh`、`start_demo_localization.sh` 與 `start_demo_amcl.sh` 會啟動四層：

```text
1. RPLIDAR S2 + rf2o + slam_toolbox
2. RealSense + EKF
3. Nav2 + 底盤 driver
4. AI 偵測 + demo_manager runtime（demo_manager_node + person_target_recovery_node）
```

`start_mapping.sh` 只啟動第 1~3 層，讓你可以用 RViz 設 goal 建圖，
再用 `record_map.sh` 儲存。

## 建置方式

來源結構：

```text
scripts/                  start/stop/demo_common + record_map
scripts/lib/              shared helpers and deskew parameters
scripts/for_rtabmap/      RTAB-Map demo scripts + README
```

用 colcon 編譯：

```bash
cd slam_toolbox_rf2o
colcon build --merge-install --packages-select demo_script_bringup
```

安裝時請保留以下完整結構。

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

把 `install/.` 複製到：

```text
/nvt_ros2_example/demo_script/
```

不要複製 `install/` 子目錄到板子。

## 1. 檔案

| 檔案 | 用途 |
|---|---|
| `scripts/start_demo.sh` | 完整 demo，slam_toolbox mapping 模式 + AI |
| `scripts/start_demo_localization.sh` | 完整 demo，slam_toolbox localization 模式 + AI |
| `scripts/start_demo_amcl.sh` | 完整 demo，map_server 固定地圖 + AMCL + AI |
| `scripts/start_demo_amcl_deskew.sh` | 完整 demo，固定地圖 + AMCL + deskew + AI |
| `scripts/start_mapping.sh` | mapping stack：SLAM + EKF + Nav2，不含 AI |
| `scripts/record_map.sh` | 儲存 pgm/yaml + posegraph（呼叫 `$SLAM_DIR/save_map.sh`） |
| `scripts/stop_demo.sh` | 關閉任一 start script 啟動的 stack |
| `scripts/demo_common.sh` | 共用函式（由 start script source） |
| `scripts/for_rtabmap/start_demo.sh` | 完整 RTAB-Map demo + AI |
| `scripts/for_rtabmap/stop_demo.sh` | 停止 RTAB-Map demo |

## 2. Mapping 與 localization 的差別

| | `start_demo.sh` | `start_demo_localization.sh` | `start_mapping.sh` |
|---|---|---|---|
| SLAM 模式 | `mapping` | `localization` | `mapping` |
| SLAM 參數 | `$SLAM_DIR/slam_toolbox_rf2o.yaml` | `$SLAM_DIR/slam_toolbox_localization.yaml` | `$SLAM_DIR/slam_toolbox_rf2o.yaml` |
| Posegraph | 不需要 | 必須存在 | 不需要 |
| 建立新 map | 是 | 否 | 是 |
| 啟動 EKF + Nav2 | 是 | 是 | 是 |
| 啟動 AI | 是 | 是 | 否 |

Mapping 流程：

```bash
./start_mapping.sh
# 用 RViz 的 2D Goal Pose / NavigateToPose 移動建圖
./record_map.sh demo_map
./stop_demo.sh
```

`record_map.sh` 會寫出：

```text
maps/demo_map.pgm
maps/demo_map.yaml
maps/demo_map.posegraph
maps/demo_map.data
```

必須在 mapping 模式執行中呼叫。

Localization 會從 localization yaml 的 `map_file_name` 讀取：

```text
<map_file_name>.posegraph
<map_file_name>.data
```

建立 posegraph 的方式（mapping 模式）：

```bash
./start_mapping.sh
./record_map.sh demo_map
./stop_demo.sh
```

接著把 `map_file_name` 設到 `slam_toolbox_localization.yaml`。

## 3. 使用方式

從部署後的 prefix（`/nvt_ros2_example/demo_script`）或來源樹的
`demo_script/scripts` 執行。

Mapping demo：

```bash
cd /nvt_ros2_example/demo_script
./start_demo.sh
```

Localization demo：

```bash
cd /nvt_ros2_example/demo_script
./start_demo_localization.sh
```

AMCL 固定地圖 demo：

```bash
cd /nvt_ros2_example/demo_script
MAP_FILE=/nvt_ros2_example/maps/slam_map_latest.yaml ./start_demo_amcl.sh
```

新入口不啟動 slam_toolbox；`map_server` 發布固定的 `/map`，AMCL 發布
`map → odom`，其餘 rf2o、RealSense／EKF、Nav2、底盤與 AI 流程沿用共用函式。
臨時障礙物由 Nav2 的雷射障礙物層處理，不寫入固定的 `/map`。

- `MAP_FILE` 預設為 `/nvt_ros2_example/maps/slam_map_latest.yaml`；需要 YAML
  與其中 `image` 指向的圖片，不需要 `.posegraph`／`.data`。
- `NAV2_PARAMS_FILE` 預設為 `$NAV2_DIR/nav2_params_amcl.yaml`，可自行指定。
- AMCL 初始位置來自上述參數檔；車子起點不同時，請用 RViz 的
  **2D Pose Estimate** 設定正確位置與方向。必須等定位 TF 就緒，才啟動 AI。
- 可加 `START_AI=0` 只啟動定位與導航；停止仍用 `./stop_demo.sh`。
- 切換模式前先停止原本的 demo。部署時須同時更新 `demo_script_bringup`
  與 `slam_toolbox_bringup`；新腳本依賴 `start_slam.sh none` 啟動 LiDAR／靜態 TF。

不含 AI 的 mapping stack：

```bash
cd /nvt_ros2_example/demo_script
./start_mapping.sh
```

mapping 時儲存 map：

```bash
./record_map.sh demo_map
```

停止任何一個：

```bash
./stop_demo.sh
```

常用變化：

```bash
START_AI=0 ./start_demo.sh          # 只跑 SLAM + EKF + Nav2
SLAM_PARAMS=/path/to/other.yaml ./start_demo_localization.sh
NAV2_PARAMS_FILE=$NAV2_DIR/nav2_params_plugin.yaml ./start_demo.sh
```

## 4. 環境變數

| 變數 | 預設 | 說明 |
|---|---|---|
| `ROS_DOMAIN_ID` | `99` | DDS domain |
| `START_AI` | `1` | 啟動 AI / recovery / demo manager |
| `NAV2_PARAMS_FILE` | `$NAV2_DIR/nav2_params_plugin.yaml` | Nav2 參數 |
| `SLAM_PARAMS` | `$SLAM_DIR/...` yaml | SLAM 參數 |
| `SLAM_DIR` | `/nvt_ros2_example/slam_toolbox` | 獨立 SLAM script |
| `RF2O_DIR` | `/nvt_ros2_example/rf2o` | 獨立 rf2o script |
| `NAV2_DIR` | `/nvt_ros2_example/nav2` | 獨立 Nav2 script |
| `EKF_DIR` | `/nvt_ros2_example/ekf` | 獨立 EKF script |
| `START_REALSENSE` | `0` | 保持 0；相機由 EKF 啟動 |
| `CAMERA_X` / `CAMERA_Y` / `CAMERA_Z` | `0.0` / `0.0` / `0.0` | AI TF 偏移 |
| `LOG_DIR` | /tmp/demo_script/logs | 程序輸出 |
| `RUN_DIR` | /tmp/demo_script | 狀態與 PID 目錄 |
| `TOPIC_WAIT` | `20` | 每個 topic 等待秒數 |
| `DEMO_READY_WAIT` | `40` | `/demo/person_markers` 的較長（非致命）等待時間，主要給 localization 模式用 |

`START_REALSENSE=1` 在 demo 中沒有用途，因為相機由 EKF 啟動。
若目前沒有相機在跑，script 會直接報錯。

在 localization 模式（`start_demo_localization.sh`）下，slam_toolbox 會載入
posegraph，`map` frame 可能短暫不存在、TF buffer 需要時間補資料。現在 script
會先等 `map -> base_link` 連續 3 次查詢成功才啟動 Nav2/AI，並給 demo_manager
最多 `DEMO_READY_WAIT` 秒發布 `/demo/person_markers`。逾時只是警告，demo 仍會
啟動；該 topic 通常幾秒後就會出現。

## 5. 各層啟動內容

### SLAM

透過 `$SLAM_DIR` + `$RF2O_DIR`：

```text
rplidar_node
rf2o_laser_odometry_node
base_footprint -> base_link -> laser 的 static TF
slam_toolbox（online_async 或 localization）
```

### EKF

透過 `$EKF_DIR/start_ekf.sh`：

```text
realsense2_camera
base_footprint -> camera_link static TF
robot_localization ekf_node
```

### Nav2

標準流程會啟動這些 Nav2 元件。

```text
controller_server（DeadbandController plugin）
planner_server / smoother_server / behavior_server
bt_navigator / waypoint_follower / route_server / docking_server
velocity_smoother / collision_monitor
keepout container
yahboomcar Mcnamu_driver
```

### AI

由 script 直接啟動，或透過 vendor helper：

```text
ai_human_detection_node
person_follow_independent_bringup ai_tf_only.launch.py
$DEMO_INSTALL/start_demo_only.sh
  |- person_target_recovery_node   (config/person_target_recovery.yaml)
  `- demo_manager_node             (config/demo_manager.yaml)
```

AI 使用 EKF 已經啟動的相機，不需要第二顆 RealSense。

demo_manager runtime 1.1.0 起，這兩個 node 都在 `demo_manager` 套件裡，
由 `start_demo_only.sh` 一起啟動、`stop_demo_only.sh` 一起停止；
原本獨立的 `person_target_recovery` prefix 已不再使用。

已安裝版本：`demo_manager` 1.1.0，位於 `$DEMO_INSTALL`
（`/nvt_ros2_example/demo_manager/install`，同步一份在
`/root/ros2_ws/install/demo_manager`）。`stop_demo_only.sh` 會先呼叫
`/demo/stop` 服務，再退回 SIGTERM/SIGKILL。

vendor tarball 的 `setup.bash`/`setup.sh` 會 chain 到打包機器的
`ai_human_detection` 路徑，而且每次 source 都執行 `sudo apt-get install`；
安裝後兩者都已移除（部署紀錄見 repo）。

## 6. 啟動流程

`start_demo.sh` 讀取模式和選項，再由 `lib/launch_stack.sh` 啟動感測器、里程計、SLAM 或 AMCL、Nav2 和選用的 AI。程序全部啟動後，`check_demo_ready.py` 用同一個時限檢查資料、TF、PID 和 Nav2 lifecycle。`start_mapping.sh` 預設關閉 AI。

標準模式直接啟動 ROS 程序。獨立的 SLAM、Nav2 啟停腳本仍供單模組除錯、RTAB-Map 與舊流程使用。`stop_demo.sh` 也沿用下層停止腳本來清理舊 PID 檔和獨立模組。

## 7. Log 與停止

新版會傳遞 LOG_DIR 給各子模組。Fast 的程序群組全部寫入 stack.pids，獨立啟動仍保留各子模組自己的 PID 檔。AI_PID_FILE 仍可覆寫直接管理的 PID 清單。執行 `./stop_demo.sh` 時也支援舊的 ai_pids。RTAB-Map 請繼續使用 for_rtabmap 內的成對腳本。

```text
/tmp/demo_script/
  state.json
  pids/stack.pids
  logs/startup.log
  logs/stop.log
  logs/<component>.log
```

## 8. 注意

```text
- start_mapping.sh 啟動 SLAM + EKF + Nav2，但不含 AI。
- Mapping demo（start_demo.sh）與 start_mapping.sh 不需要 posegraph。
- Static demo 需要 .posegraph + .data，請在 mapping 模式存。
- 相機由 EKF 擁有，不要開第二顆 RealSense。
- rf2o 由 `$RF2O_DIR/start.sh` 單獨啟動；slam_toolbox 不會啟動它。
- Nav2 預設是 DeadbandController（simple 模式）。
- START_AI=0 可以只起導航，不跑 AI。
- AI helper 會自己 source vendor workspace；這個資料夾只負責組合與 log。
- colcon package 名稱是 `demo_script_bringup`；部署位置是
  `/nvt_ros2_example/demo_script`。
```
