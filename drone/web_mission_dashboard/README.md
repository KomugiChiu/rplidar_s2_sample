# Web Mission Dashboard

[節點流程圖 PNG](node-flow-v2.zh-TW.png) · [倉儲 ROS 2 與 Gazebo 啟動](WAREHOUSE.zh-TW.md) · [自研節點與開源分工](NODES.zh-TW.md) · [開發計畫](PLAN.md) · [操作畫面 PNG](dashboard.zh-TW.png)

## 選擇執行模式

預設為純 Web。載入 ROS 2 Jazzy 後，可選 `--warehouse` 執行場景、任務及精準降落三個節點，或用 `--gazebo` 加上模型同步。`--ros` 只監看遙測。三個選項互斥。

唯讀模式可選擇錄製。在已載入 rosbag2 的終端執行 `./start.sh --ros --profile config/ros-enu.json --record-dir /tmp/warehouse-run-01`。請指定尚不存在的目錄。錄製期間固定啟動時的 Topic 清單，頁面顯示程序狀態。Ctrl+C 結束後以 `ros2 bag info /tmp/warehouse-run-01` 確認實際訊息數。Web 尚未提供回放。

## 本機展示

在本目錄執行 `./start.sh`，瀏覽器開啟 http://127.0.0.1:8080 。需要 Python 3.12 與 venv。首次啟動會在本目錄建立 .venv 並安裝 requirements.txt，需要連網。連接埠衝突時可用 `./start.sh --port 8090`。Ctrl+C 關閉。

預設場景按「開始任務」後，無人機升到 1.5 m，依序前往 A、B 與 TAG。飛行時間隨繞行和等待而改變。可以暫停、繼續、提前降落。暫停或結束後可重設，保留已編輯的場景。不同分頁共用伺服器狀態，重新整理不會重設任務。

### 地圖與任務操作

- **場景編輯**　在 2D 選貨架、紙箱、牆或矩形禁飛區，再點地圖放置。游標停下時會檢查位置，綠色可放、紅色表示衝突，送出時重新檢查。Esc 取消。拖曳對齊 0.5 m，點選物件可直接輸入東、北座標、底高、長寬高與旋轉角。橘色車道保留給堆高機。勾選往返後，任務執行時以 0.1–1.5 m/s 移動。
- **禁飛區**　按「畫多邊形」依序點選 3 到 32 個不同頂點，按「完成繪製」。多邊形不可自交，最多 10 個，可移除最後一個。矩形區和實體物件合計最多 60 個。禁飛區只限制路徑，不產生 Gazebo 實體。
- **編輯歷史**　選取物件後按 Ctrl+C、Ctrl+V 再點地圖貼上，Delete 刪除。Ctrl+Z 復原，Ctrl+Y 或 Ctrl+Shift+Z 重做，保留最近 40 次編輯。其他分頁提交、斷線或重設任務會清空本頁歷史。
- **航點任務**　在等待開始時新增、拖曳或排序最多 24 個巡檢點。輸入高度、水平速度、朝向（東為 0°，逆時針為正）、停留秒數與動作，按「套用變更」。起點與 TAG 固定。先調整高度再水平移動。拍照和巡檢只記錄模擬事件，懸停時長請填停留秒數。任務開始後須先暫停並重設才能改航點。
- **驗證航線**　每次編輯自動檢查所有航段。「驗證航線」顯示目前結果。距離只算水平路徑，時間含升降與停留，未預測堆高機等待。任一航段受阻時不能開始。測試飛行中封路時，可在預設任務起飛後立即將橫牆放在東 2、北 5 m，移除後自動重新規劃。
- **視圖與圖層**　2D 拖曳空白處平移、滾輪縮放，按「置中」重設。開啟「圖層」切換底圖、物件、堆高機、禁飛區、矩形膨脹範圍、實際占用格、路徑、航跡和航點。占用格包含多邊形的安全距離。3D 拖曳改變視角，滾輪縮放。切回 2D 編輯，兩種視圖共用同一個任務。
- **地圖與任務庫**　輸入名稱後可另存完整場景、僅地圖或僅航點。命名存檔使用目前瀏覽器與網址的 localStorage。若要跨主機或連接埠，請在場景編輯匯出完整 JSON。可載入舊版 v1 場景，沒有航點時採用預設 A、B。

透過 `./start.sh` 啟動，已接受的編輯會寫入 `${XDG_STATE_HOME:-$HOME/.local/state}/flightdeck/warehouse.json`。重啟後載入場景和航點，任務回到等待開始。不同實例可用 `--state-file /tmp/warehouse-02.json` 分開保存。直接執行 `server.py` 不帶此參數則只使用記憶體。ROS 唯讀模式不會載入或寫入場景。

### 任務事件與顯示效能

右側「任務事件」保留本次模擬最近 500 筆紀錄。輸入事件文字或任務時間（例如 `00:13`）即可篩選，右上角顯示符合筆數與總筆數。「匯出 CSV」依畫面順序下載篩選結果，含秒數、任務時間與事件。重新整理或重連可取回目前紀錄。重設任務或重啟伺服器會清空舊紀錄，請先匯出。場景存檔不包含事件。

- [地圖](static/map.js) 共用 ENU 座標換算，分開更新底圖、占用格、物件與航跡。模擬中的機體和堆高機使用 `requestAnimationFrame` 在兩筆已收到的狀態之間內插，時間窗 90 ms。系統偏好減少動態效果、停頓或狀態切換時直接採用最新值。ROS 唯讀定位與儀表不做內插。
- [3D 視圖](static/world.js) 保留機體、堆高機和未變動的占用格網格。[事件面板](static/events.js) 僅在事件或搜尋條件更新時重畫。
- 瀏覽器使用 `/ws?delta=1`，每次連線第一筆為完整快照，後續依頂層欄位取代，空物件代表沒有變動。明確收到 `null` 表示清除該值。原有 `/ws` 仍逐筆傳送完整快照及最多五筆摘要。
- 在獨立的全新示範伺服器執行 `DASHBOARD_URL=http://127.0.0.1:18080 node tests/frontend.cjs`。需要 Playwright 與 Chromium。測試會啟動及重設模擬任務，驗證靜態圖層、事件搜尋、CSV、重連與窄螢幕。

### 模型限制

伺服器採 0.5 m 四鄰格點 A*。矩形沿自身兩軸向外膨脹 0.65 m，多邊形依最近邊界距離判斷。高度只用於合成航跡和模型顯示，規劃時所有障礙物與禁飛區都阻擋整條垂直空間。未串接感測器、三維避障或飛控。3D 使用本機 Three.js 0.160.1，無 WebGL2 時使用 SVGRenderer。套件與 MIT 授權位於 `static/vendor/`，兩個範例模組已改為相對匯入。

[2D 航點與占用格](docs/workspace-2d.png) · [3D 倉庫視圖](docs/workspace-3d.png)

![倉儲巡檢](dashboard.zh-TW.png)

## Topic Manager

[五項開源專案調研與介面選型](SURVEY.md) · [設定檔範例](config/ros-enu.json) · [實際畫面](topic-manager.zh-TW.png)

- 示範模式可在頁首開啟 Topic Manager，離線編輯、載入、匯出 JSON。場景 JSON 與 Topic 設定分開保存。離線模式不會連接 ROS。
- `--ros` 模式需先載入 Jazzy，使用與目標系統相同的 ROS_DOMAIN_ID。執行 `./start.sh --ros --port 8081`，開啟 http://127.0.0.1:8081 。已安裝相容 px4_msgs 時預設訂閱 /lab_x500/fmu/out/ 下的 vehicle_local_position 與 vehicle_status，自動附加 MESSAGE_VERSION 尾碼。沒有 PX4 訊息套件時預設使用 /odom。
- 按「重新掃描」讀取 ROS graph，包含尚未有發布者的訂閱。清空名稱查看相容候選，也可輸入完整名稱。定位必填，其餘清空即可停用。確認型別、座標與機體來源後按「套用訂閱」。目前只綁定 127.0.0.1，禁止任務與場景操作，沒有飛控輸出。
- 所有分頁共用訂閱。切換會清空舊資料和軌跡。其他分頁先更新時，請重新掃描取得新設定。匯出包含目前草稿。載入後確認才套用。重啟以 `./start.sh --ros --profile config/ros-enu.json --port 8081` 指定檔案。範例假定座標系 odom，請按實際來源調整。

| 功能 | 支援訊息 | 逾時與顯示 |
|---|---|---|
| 定位 | PX4 VehicleLocalPosition、Odometry、PoseStamped | 0.3 秒。PoseStamped 無速度。保留近 600 個航跡點 |
| 模式 | PX4 VehicleStatus | 1.5 秒。原始 nav_state |
| 全域、局部路徑 | nav_msgs/Path | 10、2 秒。各最多顯示 300 點 |
| 電池 | BatteryState、PX4 BatteryStatus | 5 秒。有效比例轉成百分比 |
| 相機、點雲 | Image、CompressedImage、PointCloud2 | 2 秒。只計算頻率，仍需接收完整資料 |
| 降落目標 | PoseStamped | 1 秒。以紫圈顯示水平位置 |

標準定位與路徑資料需為同一 ENU 原點、單位公尺，header.frame_id 需符合設定。PX4 NED 轉為 ENU，設定欄只為其局部原點命名，沒有 TF2 對齊或 EKF 重設偵測。請勿直接將 map、odom 或相機 frame 混用。資料過期依主機接收時間判斷。QoS 使用 sensor data。長時間不重發的路徑會隱藏。本介面限監看用途。

## 重跑測試

- 在此目錄執行 `.venv/bin/python -m unittest discover -s tests -v`，檢查繞行、封路恢復、編輯限制與五種堆高機速度。
- 編輯器測試依下列瀏覽器測試環境另開全新的 18080 伺服器，執行 `node tests/editor.cjs`。

- 瀏覽器測試需要 Node.js 可載入 playwright 並已安裝 Chromium，也可用 CHROME_BIN 指定瀏覽器。新開 `./start.sh --port 18080`，另一終端執行 `node tests/browser.cjs`。會重寫 PNG。
- ROS 測試僅限無其他節點的隔離環境。兩個終端都先載入 Jazzy、px4_msgs 並執行 `export ROS_DOMAIN_ID=107 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`。一端執行 `./start.sh --ros --port 18081`，另一端執行 `.venv/bin/python tests/ros_smoke.py`。測試會發布合成遙測，檢查座標、速度、模式、逾時和 HTTP 403。

- Topic Manager 整合測試沿用以上隔離環境與伺服器。另開同環境終端執行 `.venv/bin/python tests/telemetry_fixture.py`，再執行 `node tests/topics.cjs`。確認訂閱切換、座標不符、型別衝突與設定匯出，並更新截圖。測試後關閉合成節點與伺服器。
