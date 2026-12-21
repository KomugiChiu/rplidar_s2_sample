# Deskew 新版穩定性驗證交接

**下一個 session 的第一件事是核對正式安裝，再做靜態驗證。車子不要移動。** 本文件是量測手冊，最新狀態以 [PROGRESS.md](../PROGRESS.md) 為準。不可把工作區、GitHub、車機正式安裝及舊的 /tmp 試用包視為同一版本。

## 1. 接手與版本檢查

開發機工作目錄為 `/home/user/Downloads/komugi/lidar/slam_toolbox_rf2o`。先讀進度、檢查 Git，保留其他工作中的變更。

```bash
cat ../PROGRESS.md
git status -sb
git log -5 --oneline
git log -1 --oneline -- need_check.md
bash demo_script/test/offline.sh
```

車機 NT98635-Ubuntu，ROS 2 Jazzy，SSH 目標 `root@192.168.50.200`。使用經授權的登入方式，不將密碼寫入紀錄。先確認主機名稱、空間、系統時間、現有 demo 與 WebUI。若有其他工作、車機重開中或底盤正在執行，先停止本次驗證，不碰其他人的程序。冷開機測試在使用者已安排開機時執行，不自行重啟。

正式目錄為 `/nvt_ros2_example/{demo_script,nav2,scan_deskew}`，WebUI 執行檔在 `/root/rplidar_s2_sample/webui/console/robot-console`。從 `../PROGRESS.md` 取得本次備份目錄，在車機 `/` 下對該目錄的 `deployed.sha256` 執行 `sha256sum -c`。任一不符時先記錄版本差異。確認：

- `lib/camera_ready.py`、`lib/nav_shutdown.py`、`measure_static.py` 及 `start_demo_amcl_deskew_for_testing.sh` 均已安裝。相機預熱檢查 0.5 秒連續量測，預熱時程序群組退出只重試一次。
- `scan_deskew/share/scan_deskew/config/deskew.yaml` 內 `max_gyro_wait_ms: 60`、`reverse_order: true`、`gyro_offset_s: 0.0`。等待遲到資料最多 60 ms，積分內部仍拒絕超過 25 ms 的缺口。
- `nav2/keepout_filter_launch.py` 應用三個獨立程序。舊版 keepout_container 已知會在關閉時崩潰。WebUI 應辨識獨立遮罩服務。
- 從 `9cd6a88` 起，`lib/nav_shutdown.py` 同時建立三個 lifecycle client，共用 6 秒探索時間，依序請求關閉。即使顯示 STOPPED，也要逐一確認服務回覆與退出碼。
- 七個 `demo_script/start*.sh` 主入口共用 launch_stack。舊的 start_all、獨立子系統及 RTAB-Map 不在此驗證範圍。不要用 WebUI 啟動本輪，也不要呼叫導航、跟隨、遙控或重播 bag。

## 2. 車上執行一輪

使用乾淨的 Bash 工作階段。預設 B 組為新版完整融合。A 組使用同一版穩定性修正及 AI，關閉融合與人體遮罩。兩組差異用於評估融合與遮罩的額外成本，若比較穩定性修正前後，須使用相同功能設定。建議交替 A、B 各三次，每次確認前一輪已清理。以下區塊在子 Shell 執行，預設先用 B 驗證。將 `group=B` 改成 `group=A` 即可跑對照組。

```bash
(
set -eo pipefail
group=B
cd /nvt_ros2_example/demo_script
source /opt/ros/jazzy/setup.bash
export START_DRIVER=false ROS_DOMAIN_ID=167 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export DEMO_SCOPED_STOP=1 KEEPOUT=1
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER DRY_RUN
unset NAV2_DIR NAV2_PARAMS_FILE DESKEW_DIR DESKEW_PARAMS RF2O_PARAMS EKF_PARAMS_FILE
export MAP_FILE=/nvt_ros2_example/maps/slam_map_latest.yaml
export KEEPOUT_MASK=/nvt_ros2_example/nav2/maps/keepout_mask.yaml
test -r "$MAP_FILE" && test -r "$KEEPOUT_MASK" || exit 1
if ps -eo comm= | grep -Ei 'Mcnamu|raspbot|realsense2_cam|rplidar_node|scan_deskew|rf2o_laser|ekf_node|^amcl$|collision_monit|ai_human_detect|robot-console'; then
  echo '有既有程序，取消本輪'
  exit 1
fi
RUN_DIR=$(mktemp -d "/tmp/deskew-${group}.XXXXXXXX")
export RUN_DIR LOG_DIR="$RUN_DIR/logs" AI_PID_FILE="$RUN_DIR/pids/stack.pids" ROS_LOG_DIR="$RUN_DIR/roslog"
echo "RUN_DIR=$RUN_DIR"
case "$group" in
  A) launch=(./start_demo_amcl_deskew.sh --ai) ;;
  B) launch=(./start_demo_amcl_deskew_for_testing.sh) ;;
  *) exit 1 ;;
esac
"${launch[@]}" --plan
DRY_RUN=1 "${launch[@]}" > "$RUN_DIR/plan"
if grep -Ei 'launch yahboomcar:|Mcnamu_driver|raspbot_driver' "$RUN_DIR/plan"; then exit 1; fi
grep -E 'launch (scan_deskew|realsense|keepout|nav2):' "$RUN_DIR/plan"
./measure_static.py cpu > "$RUN_DIR/idle.json"
cleanup() {
  if [[ -s "$AI_PID_FILE" ]]; then
    cp "$AI_PID_FILE" "$RUN_DIR/test.pids"
    ./stop_demo.sh > "$RUN_DIR/stop.log" 2>&1
  fi
}
trap cleanup EXIT
"${launch[@]}" > "$RUN_DIR/start.log" 2>&1
cp "$RUN_DIR/state.json" "$RUN_DIR/ready.json"
grep '"status":"READY"' "$RUN_DIR/ready.json"
if grep -E ' yahboomcar$' "$AI_PID_FILE"; then exit 1; fi
sleep 6
./measure_static.py cpu | tee "$RUN_DIR/cpu.json"
./measure_static.py observe | tee "$RUN_DIR/observe.json"
cleanup
trap - EXIT
cat "$RUN_DIR/stop.log"
grep -E 'scans=|masked=|coverage incomplete' "$LOG_DIR/scan_deskew.log" || true
grep -Ei 'process has died|exit code -11|segmentation fault|escalating' "$LOG_DIR"/*.log || true
while read -r pid name; do ps -o pid,stat,comm --no-headers --sid "$pid" || true; done < "$RUN_DIR/test.pids"
)
```

若 SSH 斷線或程序中途失敗，以輸出的 RUN_DIR 復查。確認是本輪 PID，重新設定同一組 RUN_DIR、LOG_DIR、AI_PID_FILE、ROS_DOMAIN_ID、LOCALHOST、START_DRIVER=false 及 DEMO_SCOPED_STOP=1 後，才從 demo_script 執行 `./stop_demo.sh`。不要用全域 pkill 或移除其他 PID 檔。

## 3. 判讀與驗收

| 項目 | 量測方法與判讀 |
|---|---|
| 啟動 | start.log 查看相機 attempt、READY 秒數、TF、Deskew endpoints、Nav2 active。保留失敗和重試紀錄。沒有 READY 不納入穩態平均。 |
| CPU | idle.json 與 cpu.json 分別取 30 個一秒樣本。mean_pct 第一欄為整機，後四欄為各核心。整機 100% 表示四核全忙，排除 idle、iowait。peak_pct 為一秒峰值。不可同時開 bag、觀測器或額外 DDS 訂閱。 |
| IMU | observe 先等 7 秒，再取 30 秒。gyro 為訊息時間戳，arrival 為接收間隔。約 200 Hz，檢查 over_25ms、nonpositive 和 max_ms。不要把傳輸延遲當作 IMU 取樣中斷。 |
| Deskew | 約 10 Hz。/scan_deskew 的非零 time_increment 計為 fallback。成功率 = 1 − fallback / scans。沒有樣本或筆數嚴重不足時判為資料不足。穩態目標為零退回、零 IMU 時間戳缺口。另列啟動、訂閱連入與關閉階段。日誌 raw_before_current 是本圈之前的累計值。 |
| 定位 | 比較 /odom_rf2o 約 10 Hz、/odometry/filtered 約 50 Hz 的 count、max_xy_mm、max_yaw_deg。皆相對第一筆，無外部真值，不能推論動態定位精度。cmd_count 與 cmd_peak 檢查意外指令，任何非零指令都須中止調查。 |
| 關閉 | stop.log 中 navigation、localization、keepout 應全部 shutdown=True。核對 nav2.log 和 keepout.log 中 collision_monitor、map_server、costmap_filter_info_server、lifecycle_manager 已正常退出，無 -11、-6、強制終止或殘留 PID。 |

需進一步排查時，另跑一輪，在 READY 後、cleanup 前執行 `./record_amcl_bag.sh --label B_static --seconds 120 --output "$RUN_DIR/bags"`。保持同一環境。核對 trial.json 的 missing、/map、/tf_static、/gyro_corrected、/odom_rf2o_cov、/scan_static 和 /person_infos。錄製會改變 CPU 和 DDS 負載，另列結果。原始資料可能含地圖及人物位置，不上傳 Git。

## 4. 既有參考與回報

2026-12-21 使用 NT98635、Jazzy、底盤停用、WebUI 未啟動。以下為**暫存版本**已測結果，供正式安裝再驗證。兩輪皆首次啟動，關閉無崩潰。

| 量測 | C3 | C4 |
|---|---:|---:|
| READY | 33 s | 39 s |
| 整機平均 / 峰值 | 33.25% / 41.05% | 36.67% / 55.45% |
| 前 200 圈日誌 raw_before_current | 2 | 8 |
| 穩態補償成功 | 300 / 300 | 301 / 301 |
| IMU 最大時間戳間隔 | 13.53 ms | 14.72 ms |
| EKF 最大偏航變化 | 0.0822° | 0.0966° |

修正前同功能組的前 200 圈日誌為 73 次退回、整機平均 29.61%。各輪人體遮罩工作量和背景程序不同，不能直接歸因 CPU 差異。正式版測試的本機紀錄見 `/home/user/Downloads/komugi/work_log/WORKLOG_2026-12-21_deskew_deploy.json`。

正式部署時，202d8e8 曾在關閉時找不到 navigation 服務，collision_monitor 以 -11 退出。9cd6a88 複測整機平均 38.45%，觀測到 287 圈中 1 圈退回，IMU 最大間隔 44.49 ms。此輪導航完成關閉但回覆逾時。9b5c6df 將導航回覆上限調至 12 秒，保留其他服務時間，外層仍限 26 秒。最後一輪只驗啟停，35 秒 READY，三個服務均正常關閉。請優先重測穩態缺口，並確認高負載下關閉仍正常。

把每輪結果、版本、地圖、是否冷啟動、功能開關、相機重試、遮罩次數、異常和退出狀態存入 `/home/user/Downloads/komugi/work_log`，更新 `../PROGRESS.md`。優先補長時間靜態與冷啟動驗證。WebUI 實際重載禁行區另列，未取得變更地圖授權時只讀檢查。不要自動進行動態測試。
