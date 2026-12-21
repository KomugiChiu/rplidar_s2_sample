# demo_script 腳本說明（README_script）

本文件依目前 `demo_script/scripts/` 內容整理各入口與內部腳本的功能。
板子上部署路徑為 `/nvt_ros2_example/demo_script`；建置時 `scripts/` 下的入口腳本會被展平安裝到部署根目錄，`scripts/lib/` 安裝為 `lib/`，`scripts/for_rtabmap/` 安裝為 `for_rtabmap/`。`test/` 不會安裝到板子。

## 1. 入口腳本總覽

| 腳本 | 功能 | 模式 | AI | Deskew |
|---|---|---|---|---|
| `start_demo.sh` | 統一啟動入口，解析參數後呼叫 `lib/launch_stack.sh` | 可選 mapping / localization / amcl | 預設依模式 | 可選 `--deskew` |
| `start_mapping.sh` | 快速建圖（slam_toolbox async mapping + rf2o + Nav2） | mapping | 關閉 | 無 |
| `start_mapping_deskew.sh` | 建圖 + 雷射掃描去畸變（`/scan_deskew`、`/scan_mapping`） | mapping | 關閉 | 有 |
| `start_demo_localization.sh` | 使用已存 posegraph 的 slam_toolbox 定位 | localization | 開啟 | 無（不支援） |
| `start_demo_amcl.sh` | AMCL 定位 + Nav2 導航 + AI | amcl | 開啟 | 無 |
| `start_demo_amcl_deskew.sh` | AMCL 定位 + Deskew + AI | amcl | 開啟 | 有 |
| `start_demo_amcl_deskew_for_testing.sh` | 固定地圖 AMCL + Deskew + AI + 里程計融合 + 人體過濾 | amcl | 開啟 | 有 |
| `stop_demo.sh` | 停止整個 demo stack 並更新狀態 | — | — | — |
| `status_demo.sh` | 印出 `state.json` 內容 | — | — | — |
| `record_amcl_bag.sh` | 錄製定位對照資料並核對必要 Topic | AMCL READY | 依執行狀態 | 依執行狀態 |
| `record_map.sh` | 儲存目前 slam_toolbox 地圖與 posegraph | mapping | — | — |
| `restart_realsense.py` | RealSense 相機程序檢查與重啟 | — | — | — |
| `check_demo_ready.py` | 啟動後就緒檢查（topic、TF、PID、Nav2 lifecycle） | — | — | — |
| `demo_common.sh` | 舊版 sourced API，供 `for_rtabmap` 使用 | — | — | — |

### 各入口腳本說明

- **`start_mapping.sh`**
  等於 `start_demo.sh --mode mapping`，並強制 `START_AI=0`。使用 `/nvt_ros2_example/slam_toolbox/slam_toolbox_rf2o.yaml` 與 fast mapping 流程。

- **`start_mapping_deskew.sh`**
  等於 `start_demo.sh --mode mapping --deskew`，並強制 `START_AI=0`。額外啟動 `scan_deskew_node`，RF2O 改用 `/scan_deskew`，slam_toolbox 改用 `/scan_mapping`，EKF 調整為 50 Hz。

- **`start_demo_localization.sh`**
  等於 `start_demo.sh --mode localization`。使用 `slam_toolbox_localization.yaml` 與 `localization_launch.py`，啟動前會確認 posegraph 與 `.data` 存在；預設開啟 AI。不支援 `--deskew`。

- **`start_demo_amcl.sh`**
  等於 `start_demo.sh --mode amcl`。預設地圖為 `${MAP_DIR:-/nvt_ros2_example/maps}/slam_map_latest.yaml`，可用 `MAP_FILE` 或 `--map` 指定其他地圖；預設開啟 AI。

- **`start_demo_amcl_deskew.sh`**
  等於 `start_demo.sh --mode amcl --deskew`。以 `scan_deskew_node` 提供 `/scan_deskew`，AMCL 與 RF2O 使用 deskew 後掃描，EKF 調整為 50 Hz；Nav2 costmap / keepout 仍保留原始 `/scan`。

- **`stop_demo.sh`**
  先取得控制鎖，將狀態更新為 `STOPPING`，停止 PID 檔（`$RUN_DIR/pids/stack.pids`）內記錄的程序群組（先停底盤和跟隨，再請 Nav2 和禁行區生命週期管理器關閉，最後送 `SIGINT`，等待 6 秒後才強制停止殘留程序），再依序呼叫子系統停止腳本：
  `demo_manager/install/stop_demo_only.sh`、`rf2o/stop.sh`、`slam_toolbox/stop_slam.sh`、`nav2/stop_nav2.sh`、`ekf/stop_ekf.sh`。
  全部完成後狀態設為 `STOPPED`。支援 `DRY_RUN=1` 僅列出會停止的項目。

- **`status_demo.sh`**
  直接輸出 `RUN_DIR/state.json`，若不存在則輸出 `{"status":"UNKNOWN"}`。狀態欄位包含 `status`、`mode`、`ai`、`deskew`、`fast`、`keepout`、`updated`、`map`；狀態可能為 `STARTING`、`CHECKING`、`READY`、`FAILED`、`STOPPING`、`STOPPED`。

- **`record_map.sh`**
  包裝 `$SLAM_DIR/save_map.sh`，僅能在 mapping 模式（slam_toolbox 正在運行）使用。

  ```bash
  ./record_map.sh                      # 預設 maps/slam_map_<timestamp>
  ./record_map.sh demo_map             # 指定名稱
  MAP_DIR=/tmp/test ./record_map.sh x  # 指定輸出目錄
  ```

  會輸出 `<prefix>.pgm`、`<prefix>.yaml`、`<prefix>.posegraph`、`<prefix>.data`。`MAP_DIR` 預設為 `/nvt_ros2_example/maps`。

## 2. 統一入口 `start_demo.sh`

```text
start_demo.sh --mode mapping|localization|amcl [--ai|--no-ai] [--deskew]
              [--map FILE] [--keepout|--no-keepout] [--plan]
```

| 參數 | 說明 |
|---|---|
| `--mode mapping\|localization\|amcl` | 選擇模式；未指定時預設 mapping 且 AI 開啟 |
| `--deskew` | 啟用掃描去畸變（localization 模式不可用） |
| `--ai` / `--no-ai` | 開關 AI（偵測、TF、person recovery、demo manager） |
| `--keepout` / `--no-keepout` | 開關 keepout filter，預設開啟 |
| `--map FILE` | 僅 AMCL 模式可用，指定地圖 yaml |
| `--plan` | 只印出解析後的模式參數後退出，不啟動 |
| `--fast` | 相容舊呼叫，目前不改變行為 |
| `--help` | 顯示用法 |

行為重點：

- 明確指定 `--mode mapping` 時 AI 預設關閉；完全不給參數（預設 mapping）時 AI 預設開啟。各 `start_*.sh` wrapper 已固定對應的 AI 預設值。
- 啟動前會檢查參數、檔案、序列埠、是否已有 demo 程序，並以 `control.lock` 避免同時啟動/停止。
- 清理舊 PID 檔後寫入 `state.json=STARTING`，把每個子程序以 `setsid` 背景啟動並記錄到 `pids/stack.pids`，log 寫到 `$RUN_DIR/logs/<name>.log`，整體啟動輸出在 `startup.log`。
- 確認相機啟動與連續 0.5 秒的陀螺儀資料後，再平行啟動其餘元件並執行 `check_demo_ready.py`；成功設為 `READY`，失敗離開碼為 `2`、狀態 `FAILED`，程序保留供診斷，需執行 `stop_demo.sh` 後再重試。
- `DRY_RUN=1` 只印出啟動命令，不實際啟動；常用於離線測試。

## 3. 啟動元件（`lib/launch_stack.sh`）

依模式與選項啟動：

- 固定：`tf_base`、`tf_laser`、`rplidar`（rplidar_ros S2 launch）、`rf2o`、`realsense`（在隔離環境中啟動 rs_launch.py）、`tf_camera`、`ekf`、`yahboomcar`（`Mcnamu_driver`，可用 `START_DRIVER=false` 停用）。
- 選項：`scan_deskew`（`--deskew`）、`keepout`（`KEEPOUT=1`）。
- 模式：`slam`（mapping 或 localization 時啟動 slam_toolbox 對應 launch；AMCL 模式不啟動）。
- 導航：`nav2`（`$NAV2_DIR/bringup_bond_launch.py`，AMCL 模式使用 `nav2_params_amcl.yaml`，其餘使用 `nav2_params_plugin.yaml`）。
- AI（`START_AI=1`）：`ai_tf`、`ai_node`（`ai_human_detection_node`）、`person_recovery`（`person_target_recovery_node`）、`demo_manager`（`demo_manager_node`）。

## 4. 就緒檢查 `check_demo_ready.py`

由 `lib/launch_stack.sh` 自動呼叫，也可手動執行：

```bash
python3 scripts/check_demo_ready.py --timeout 60 --pid-file /tmp/demo_script/pids/stack.pids \
  [--deskew] [--slam-map|--localization]
```

檢查項目：

1. PID 檔內所有程序仍存活（排除 zombie）。
2. 必要 topic 有資料且非空：`/scan`、`/odom_rf2o`、`/odometry/filtered`、`/map`、RealSense 彩色/對齊深度/gyro；Deskew 模式加 `/scan_deskew` 與 raw depth；Deskew + localization/mapping 加 `/scan_mapping`；AI 開啟時加 `/person_infos`、`/person_infos_stable`、`/demo/person_markers`、`/debug_image/compressed`。
3. TF `map -> base_link` 與 `map -> laser` 在掃描時間戳可查詢（Deskew 模式要求連續掃描與時效）。
4. 若帶 `--slam-map`（mapping/localization），確認 `/map` publisher 為 `slam_toolbox`；Deskew 模式確認 `/scan_deskew`、`/scan_mapping` 的訂閱者符合預期。
5. 在 `/map` 有資料後，對 Nav2 的 5 個 lifecycle node 呼叫 `/<node>/get_state` 並要求 `ACTIVE`：
   `controller_server`、`planner_server`、`bt_navigator`、`velocity_smoother`、`collision_monitor`。
   （`map_server`、`amcl`、`lifecycle_manager_*`、`waypoint_follower` 不在此清單，透過 topic/TF 行為面確認。）

輸出會列出 `[ready] result=READY|NOT READY`、各 PID 狀態、各 topic 訊息數/頻率、TF、Nav2 lifecycle 與 Deskew endpoints；成功 exit 0，失敗 exit 2。

## 5. RealSense 輔助 `restart_realsense.py`

```bash
python3 scripts/restart_realsense.py --status   # 只顯示紀錄與實際 PID，不重啟
python3 scripts/restart_realsense.py            # 重啟相機 launch
python3 scripts/restart_realsense.py --reset    # 重啟時要求相機 hardware reset
```

- 從 `/proc` 找出 `realsense2_camera` launch 與 `realsense2_camera_node`，並比對 `pids/stack.pids`、`ai_pids`、`/tmp/slam_toolbox_rf2o_ekf/pids` 的 ownership，避免重複啟動未受管理的相機。
- 使用 `control.lock` 避免與其他啟動/停止操作衝突。
- 用於相機 crash（例如 SIGSEGV `exit code -11`）後的復原。

## 6. 內部函式庫 `scripts/lib/`

| 檔案 | 功能 |
|---|---|
| `common.sh` | 共用環境預設（`ROS_DOMAIN_ID=99`、各子系統預設路徑）、workspace source、`demo_log`、`demo_die`、posegraph 驗證、topic 等待等共用函式；只能被 source |
| `paths.sh` | `RUN_DIR=/tmp/demo_script`、`LOG_DIR`、`AI_PID_FILE`、`demo_state` 寫入 `state.json`、`demo_lock` 取得 `control.lock` |
| `process.sh` | `demo_start_bg`：以 `setsid` 啟動背景程序、輸出 log、記錄 PID 到 stack.pids |
| `launch_stack.sh` | mapping/localization/amcl 的主要啟動實作：前檢、參數驗證、相機預熱、平行啟動其餘節點、呼叫就緒檢查 |
| `ai.sh` | AI 環境 source 與 AI 元件啟動（`ai_node`、`ai_tf`、person recovery、demo manager） |
| `mapping_deskew.sh` | mapping + deskew 執行期設定：產生 `$RUN_DIR/deskew_slam.yaml`、`deskew_rf2o.yaml`、`deskew_ekf.yaml` |
| `amcl_deskew.sh` | amcl + deskew 執行期設定：產生 `/tmp/static-deskew.XXXXXXXX/{nav2,rf2o,ekf}.yaml` |
| `navigation.sh` | `demo_start_nav2`：以 `SKIP_CHECK=1` 呼叫 `$NAV2_DIR/start_nav2.sh`，避免重複前檢 |
| `stop.sh` | `stop_demo.sh` 實際停止流程（PID 檔程序群組 + 子系統 stop 腳本） |

## 7. 常用操作範例

```bash
cd /nvt_ros2_example/demo_script

# 建圖並存圖
./start_mapping.sh
./status_demo.sh
./record_map.sh lab_map
./stop_demo.sh

# AMCL 使用指定地圖
MAP_FILE=/nvt_ros2_example/maps/lab_map.yaml ./start_demo_amcl.sh
./stop_demo.sh

# 先看會啟動哪些命令（不實際啟動）
DRY_RUN=1 ./start_demo_amcl_deskew.sh
```

## 8. 常用環境變數

| 變數 | 說明 |
|---|---|
| `ROS_DOMAIN_ID` | 預設 `99` |
| `RUN_DIR` / `LOG_DIR` | 狀態、PID 與 log 目錄，預設 `/tmp/demo_script`、`/tmp/demo_script/logs` |
| `READY_TIMEOUT` | 啟動就緒等待秒數，預設 `60` |
| `MAP_FILE` | AMCL 使用的地圖 yaml；`--map` 會設定它 |
| `MAP_DIR` | 地圖輸出/預設搜尋目錄（`record_map.sh`、AMCL 預設地圖） |
| `START_AI` | `1`/`0` 是否啟動 AI 與 demo manager |
| `START_DRIVER` | `false` 時不啟動 `Mcnamu_driver` |
| `KEEPOUT` / `KEEPOUT_MASK` | keepout filter 開關與遮罩檔路徑 |
| `DRY_RUN` | `1` 只印出啟動/停止動作 |
| `SERIAL_PORT` | LiDAR 序列埠，預設 `/dev/ttyUSB0` |
| `DESKEW_DIR` / `DESKEW_PARAMS` | scan_deskew 執行檔與參數路徑 |
| `SLAM_DIR`、`RF2O_DIR`、`EKF_DIR`、`NAV2_DIR`、`RPLIDAR_WS`、`REALSENSE_WS`、`AI_WS`、`DEMO_INSTALL`、`ROBOT_WS`、`PLUGIN_WS`、`LIBRARY_WS` | 各子系統路徑覆寫，一般沿用板子預設即可 |
