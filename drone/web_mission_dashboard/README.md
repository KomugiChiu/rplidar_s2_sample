# Web Mission Dashboard

[開發計畫](PLAN.md) · [操作畫面 PNG](dashboard.zh-TW.png)

## 本機展示

在本目錄執行 `./start.sh`，瀏覽器開啟 http://127.0.0.1:8080 。需要 Python 3.12 與 venv。首次啟動會在本目錄建立 .venv 並安裝 requirements.txt，需要連網。連接埠衝突時可用 `./start.sh --port 8090`。Ctrl+C 關閉。

按「開始任務」執行 60 秒的合成航線。可暫停、繼續或提前降落，暫停或結束後可重設。不同分頁共用伺服器狀態，重新整理不重設任務。航線時間不含暫停與提前下降。堆高機、繞行與降落均為預設示意，未執行避障或視覺辨識。

![倉儲巡檢](dashboard.zh-TW.png)

## ROS 2 唯讀

在已載入 ROS 2 Jazzy 與匹配 PX4 的 px4_msgs 工作區環境中執行 `./start.sh --ros`。使用與 SITL 相同的 ROS_DOMAIN_ID。伺服器只綁定 127.0.0.1，拒絕任務 POST，不發布飛控訊息。請以單程序運行。

- 訂閱 /lab_x500/fmu/out/vehicle_local_position 和 vehicle_status，依 MESSAGE_VERSION 自動加上 _vN。QoS 使用 sensor data。
- 顯示近 600 個定位點、相對高度、三軸合速度與原始 nav_state。無有效資料時清空對應讀值。軌跡座標是 PX4 局部原點，尚未處理 EKF 原點重設，不能用於導引。
- 目前無相機、三維點雲或實際任務控制。合成資料模式與 ROS 2 模式須分開啟動。

## 重跑測試

- 瀏覽器測試需要 Node.js 可載入 playwright 並已安裝 Chromium，也可用 CHROME_BIN 指定瀏覽器。新開 `./start.sh --port 18080`，另一終端執行 `node tests/browser.cjs`。會重寫 PNG。
- ROS 測試僅限無其他節點的隔離環境。兩個終端都先載入 Jazzy、px4_msgs 並執行 `export ROS_DOMAIN_ID=107 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`。一端執行 `./start.sh --ros --port 18081`，另一端執行 `.venv/bin/python tests/ros_smoke.py`。測試會發布合成遙測，檢查座標、速度、模式、逾時和 HTTP 403。
