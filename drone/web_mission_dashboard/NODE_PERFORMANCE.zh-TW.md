# Node Manager 與儀表板 CPU 測試

2026-12-27 在 i5-1335U、Linux、ROS 2 Jazzy 的本機隔離 domain 146 進行。100% 表示占滿一個邏輯核心。每組量測 12 秒，數值為該時間窗的平均值。這些是短時間的開發機數據，未測機載 ARM 平台。

## 唯讀伺服器

10 個合成 ROS 節點建立 10 或 500 個額外的 String 發布端點，另外持續發布 20 Hz 的 /odom。多出的 Topic 供 ROS Graph 探索，未傳送大量訊息。儀表板只訂閱 /odom。保留一條主儀表板 WebSocket，另以 0、1 或 4 條 Node Manager 連線每 2 秒要求更新。CPU 取自伺服器程序的 /proc/PID/stat，未計入測試發布者或用戶端。

| 額外 Topic | 面板連線 | 原版 CPU | 優化後 CPU | 12 秒內傳送完整拓撲次數，原版 → 優化後 |
|---:|---:|---:|---:|---:|
| 10 | 0 | 33.33% | 5.83% | 0 → 0 |
| 10 | 1 | 32.83% | 5.83% | 6 → 1 |
| 10 | 4 | 32.33% | 6.00% | 24 → 4 |
| 500 | 0 | 32.58% | 6.08% | 0 → 0 |
| 500 | 1 | 33.83% | 6.67% | 6 → 1 |
| 500 | 4 | 34.00% | 6.25% | 24 → 4 |

500 個 Topic、四條連線時，Node Manager 的 JSON 本文合計由 1,438,440 降至 242,832 bytes，減少 83.1%。這是解壓後的資料量。開啟面板時，各次取樣回報的 /odom 接收頻率均為 20.0 Hz。單連線首次請求由 39.43 ms 變成 44.27 ms，後續五次請求的最大延遲由 33.01 ms 降至 10.12 ms。小幅差異可能來自調度與背景負載，不宜推論多開面板能降低 CPU。

## 瀏覽器與模擬任務

另外以 1440 × 960 的無頭 Chromium 執行單頁測試，500 個額外 Topic，開面板後選取 bench_0。透過 Chromium 的 SystemInfo.getProcessInfo 合計兩次取樣都存在的瀏覽器程序 CPU 時間。伺服器與 Chromium 分開計算。倉庫使用預設 2D 模擬任務，先量關閉、再量開啟，兩段所處的任務階段不同。

| 模式 | Node Manager | Chromium CPU | 伺服器 CPU |
|---|---|---:|---:|
| ROS 唯讀，20 Hz 里程計 | 關閉 | 1.75% | 6.08% |
| ROS 唯讀，20 Hz 里程計 | 開啟 | 2.33% | 6.25% |
| 倉庫任務運行，2D 地圖 | 關閉 | 49.07% | 8.75% |
| 倉庫任務運行，2D 地圖 | 開啟 | 4.17% | 9.58% |

倉庫的主要前端消耗來自持續繪製移動中的地圖。調整繪製前 Chromium 在關閉面板時為 60.32%，開啟時為 65.07%。調整後以約 30 ms 的間隔更新合成位姿，面板遮住地圖或分頁隱藏時暫停模擬地圖繪製。關閉面板時使用最新位姿，不補播過去的動畫。伺服器仍持續執行任務與發布 ROS 資料。前景繪圖負擔仍明顯，實際裝置的圖形加速與解析度會影響測量，不能直接套用到機載板。

## 如何限制消耗

- ROS Graph 探索直接使用 rclpy。Node Manager 不會執行 ros2 node list、ros2 topic list、ros2 topic hz 或為每個 Topic 建立訂閱。選用錄製時伺服器才會另外啟動一次 ros2 bag record。
- 唯讀模式保留一個 SingleThreadedExecutor，讓 DDS 收到資料時喚醒。沒有資料時最多等待 100 ms，切換訂閱須等待當前等待結束。舊版每隔 1 ms 非阻塞輪詢並反覆加入與移除節點。只把輪詢改成 10 ms、批次處理的中間版本，500 個 Topic 開四個面板仍用 8.17%。
- 只在面板可見時請求掃描。每次探索按節點取得發布、訂閱、服務清單。相同的端點沿用 QoS，30 秒後在下一次掃描重新查詢。同名節點或相同型別的端點重啟可能延後顯示。跨分頁共用快取，2 秒內的手動掃描也會共用。Topic Manager 僅在開啟、手動操作及套用訂閱時查詢 Graph。
- 每條新連線先傳完整快照。啟用 delta 時，只在拓撲改變才重傳清單，其餘回覆只更新觀測狀態和少量中繼資料。未啟用 delta 的用戶端仍可取得完整資料。
- 尚未量測 500 路高頻訊息、影像與點雲吞吐、拓撲持續變動、3D WebGL、PX4 或 Gazebo 負載。大量資料訂閱和大量可探索的名稱需分別壓測。12 秒視窗不涵蓋長時間定期刷新成本，另以單元測試驗證快取到期與變更。

## 重跑

在 web_mission_dashboard 目錄使用未占用的 146 domain 與 18146 連接埠。瀏覽器測試另需 Node、Playwright 與 Chromium，可使用 CHROME_BIN 指定執行檔。命令測量目前版本，若另有舊版副本，可用 --server 指向舊版 server.py 做對照。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=146 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_LOG_DIR=$(mktemp -d)
.venv/bin/python tests/node_cpu.py --topics 10
.venv/bin/python tests/node_cpu.py --topics 500
.venv/bin/python tests/node_cpu.py --topics 500 --browser
.venv/bin/python tests/node_cpu.py --topics 500 --browser --warehouse
.venv/bin/python -m unittest discover -s tests
```

伺服器測試輸出 JSON 行至終端與 ROS_LOG_DIR/cpu.jsonl。瀏覽器測試輸出至終端。可用 --seconds 60 延長各組時間窗，測量定期快取刷新。倉庫測試須在任務結束前完成兩個時間窗，建議保留預設 12 秒。
