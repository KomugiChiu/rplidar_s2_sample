# Web Mission Dashboard

[自研節點與開源分工](NODES.zh-TW.md) · [開發計畫](PLAN.md) · [操作畫面 PNG](dashboard.zh-TW.png)

## 本機展示

在本目錄執行 `./start.sh`，瀏覽器開啟 http://127.0.0.1:8080 。需要 Python 3.12 與 venv。首次啟動會在本目錄建立 .venv 並安裝 requirements.txt，需要連網。連接埠衝突時可用 `./start.sh --port 8090`。Ctrl+C 關閉。

按「開始任務」後，無人機升到 1.5 m，依序前往 A、B 與 TAG。飛行時間隨繞行和等待而改變。可以暫停、繼續、提前降落。暫停或結束後可重設，保留已編輯的場景。不同分頁共用伺服器狀態，重新整理不會重設任務。

### 編輯與展示

1. 點選「＋ 貨架」、「＋ 紙箱」或「＋ 牆壁」，再點地圖放置，Esc 取消。可在飛行前或途中操作。位置以 0.5 m 為單位。貨架為 2 × 2 m，紙箱為 1 × 1 m，牆壁為 4 × 1 m。
2. 直接拖曳，放開後套用。點選物件後可用「刪除」或 Delete 移除，牆壁可旋轉 90°。橘色車道保留給堆高機。與無人機、任務點距離太近或與其他物件重疊的編輯會被拒絕。
3. 勾選「堆高機往返」可在任務中啟停堆高機。速度範圍 0.1–1.5 m/s。暫停任務同時停止車輛。關閉往返會讓車停在原地。
4. 「匯出 JSON」保存障礙物、堆高機開關與速度。按「載入場景」套用，保留當下任務位置與時間。伺服器重啟會還原預設配置，請先匯出。最多 60 個物件。版本過期時重新操作。
5. 示範繞行時在 A、B 之間放一個紙箱，例如東 8、北 8 m。示範封路時，起飛前在 START 與 A 中間放一面橫牆（東 2、北 5 m），牆的右端貼齊左側貨架。起飛後等待封路提示，刪牆後會自動繼續。

### 模型限制

此為合成資料。伺服器直接讀取場景幾何，採 0.5 m 四鄰格點 A*，將障礙邊界向外擴 0.65 m，固定高度水平繞行。編輯生效或車輛占用格改變時重算。不可達時只畫可達航段，到無路可走的任務點前懸停。車輛與無人機過近時車輛讓行。此模型未預測煞車距離、未串接感測器或視覺降落。網頁無飛控輸出。

![倉儲巡檢](dashboard.zh-TW.png)

## Topic Manager

[五項開源專案調研與介面選型](SURVEY.md) · [設定檔範例](config/ros-enu.json) · [實際畫面](topic-manager.zh-TW.png)

- 示範模式可在頁首開啟 Topic Manager，離線編輯、載入、匯出 JSON。場景 JSON 與 Topic 設定分開保存。離線模式不會連接 ROS。
- ROS 2 模式需先載入 Jazzy，使用與目標系統相同的 ROS_DOMAIN_ID。執行 `./start.sh --ros --port 8081`，開啟 http://127.0.0.1:8081 。已安裝相容 px4_msgs 時預設訂閱 /lab_x500/fmu/out/ 下的 vehicle_local_position 與 vehicle_status，自動附加 MESSAGE_VERSION 尾碼。沒有 PX4 訊息套件時預設使用 /odom。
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
