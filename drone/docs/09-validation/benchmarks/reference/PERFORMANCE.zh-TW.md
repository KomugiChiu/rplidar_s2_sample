# Dashboard 效能控制與實測

[回到操作說明](../../../08-operations/reference/README.md#效能設定) · [倉庫模式畫面](../../../05-modules/dashboard/figures/performance-demo.png) · [ROS 分頁與訂閱數](../../../05-modules/dashboard/figures/performance-ros.png)

2026-12-27，Linux、i5-1335U，無頭 Chromium。CPU 的 100% 等於一個邏輯核心。測試使用本機合成資料，未涵蓋 Gazebo、實機、ARM 平台或長時間穩定性。

## 標準與省電模式

每輪啟動新伺服器，1440 × 960，使用預設 2D 任務。先跑標準模式，暫停並重設後跑省電模式。兩組皆保留回放錄製，關閉設定面板，開始後等 1.1 秒再取樣 6 秒。各欄為三輪中位數。

| 模式 | Chromium CPU | Server CPU | 主連線訊息數 | 訊息合計（bytes） |
|---|---:|---:|---:|---:|
| 標準（15 FPS、10 Hz） | 30.81% | 2.33% | 59 | 32,198 |
| 省電（5 FPS、2 Hz） | 4.66% | 1.83% | 12 | 8,013 |

省電模式同時降低狀態頻率、取消內插與停傳航跡。Chromium CPU 約減少 85%，主連線訊息量約減少 75%。瀏覽器 CPU 三次讀值分別為 30.61 / 31.97 / 30.81% 及 4.50 / 4.66 / 4.83%。此比較只涵蓋任務起飛及初段，無法單獨歸因到某個開關。伺服器的差異較小，請勿推算整機耗電量。

瀏覽器使用 CDP SystemInfo.getProcessInfo 的程序 CPU 時間差，計入兩次皆存在的程序。伺服器計算 /proc/PID/stat 的使用者與核心時間差。資料量是 Playwright 接收的 WebSocket 訊息本文，未計算壓縮、標頭及重傳。

## JPEG 預覽

將 docs/workspace-2d.png 轉為 RGB 並縮至 160 × 120，比較同一幀的 Base64 欄位長度（JPEG 含 data URI 前綴）。原始 RGB 為 76,800 bytes，省電 Q40 為 3,131，標準 Q55 為 3,607，展示 Q70 為 4,383，自訂 Q100 為 18,187。此為單張範例，不代表實際線路流量。

Jazzy 測試透過相機端 camera_relay.py 先壓縮，Dashboard 再依分頁轉成 JPEG。Chromium 同時驗證 Q70 和 Q55，第二頁切換至 Q100、Q40 再回到 Q55。5 秒內開啟相機收到 19 張預覽，主連線合計 133,583 bytes。關閉後收到 0 張、838 bytes。測試影像使用變動色帶。壓縮 Topic 的獨立錄製驗證通過 25/25 筆。

## ROS 2 動態訂閱（舊版原始像素基準）

使用 Jazzy、LOCALHOST domain 154，持續發布 20 Hz 的 320 × 240 RGB8 合成影像，每幀改變第一個像素。只留一個觀看分頁，狀態傳輸 10 Hz、預覽上限 5 Hz，保持雷射、目標、定位及電池需求不變。關閉相機後等待實際訂閱釋放。每段量測 5 秒。

| 前視相機 | 收到的相機預覽 | WebSocket 本文（bytes） | Server CPU |
|---|---:|---:|---:|
| 開啟 | 20 | 1,634,341 | 17.60% |
| 關閉 | 0 | 840 | 13.39% |

此組測試使用高度重複的合成資料，靜態內容會被增量傳輸略過。資料量含其他狀態更新，不能作為真實網路頻寬估算。頻率是上限，傳輸取樣、ROS 排程和訊息到達時間都會影響實際幀數。

- 同時開啟兩個分頁，測試發布端觀察到最多一個相機訂閱。關閉其中一頁的相機，另一頁仍可接收。將最後一頁隱藏，經過 3 秒等待後釋放，再顯示時重新建立。全部離線後只留下本例設定的定位與電池。
- 另以獨立 rosbag2 測試確認，相機訂閱數由 1 增至 2，Dashboard 取消訂閱後降回 1。此後發布的 25 筆影像皆寫入 bag。錄製期間變更 Profile 回傳 409，唯讀模式切換合成回放回傳 403，無效的 999 Hz 請求被拒絕。
- 使用 Topic Manager 切換 Profile 時，新訂閱建立失敗會保留原設定。以相同 Topic 綁定多個用途時，共用同一個 DDS 端點。釋放計時依各用途計算。
- 主圖層、訂閱、頻率與效能列都透過現有的 /ws?delta=1&managed=1 連線設定。首次連線後 5 秒內要送出設定，修改時重送整份。伺服器僅接受既有功能名稱，實際 Topic 必須先在共用 Profile 中設定。舊版 /ws 與 /ws?delta=1 保留完整資料需求，舊客戶端連線期間會保留對應訂閱。

範例請求只要求雷射、全域路徑，以及合成模式的預定航線和 2D 航跡。

```json
{"mode":"standard","quality":55,"hz":10,"sensor_hz":5,"keys":["scan","global_path"],"layers":["path","trail"],"stats":true}
```

## 重跑方式

從 web_mission_dashboard 目錄執行。瀏覽器測試需要 Node.js 能載入 playwright，可用 CHROME_BIN 指定 Chromium。每輪使用空白的獨立伺服器。設定 PERF_SHOTS 可指定截圖檔名前綴。

```bash
.venv/bin/python -B -m unittest discover -s tests -v
(
  set -e
  .venv/bin/python server.py --port 18080 &
  pid=$!
  trap 'kill -INT "$pid" 2>/dev/null || true' EXIT
  sleep 1
  kill -0 "$pid"
  SERVER_PID="$pid" node tests/performance.cjs
)
```

ROS 測試會自建伺服器，使用未占用的本機 domain 154、18154 與 18155 連接埠。錄製測試使用暫存目錄，需安裝 rosbag2。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=154 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONPATH="$PWD:$PYTHONPATH"
.venv/bin/python tests/performance_ros.py
.venv/bin/python tests/performance_bag.py
```
