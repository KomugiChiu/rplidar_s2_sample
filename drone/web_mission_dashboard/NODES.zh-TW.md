# 無人機專案的自研 ROS 2 節點與開源分工

截至 2026-12-26，`drone/` 工作目錄包含 **2 個功能節點、2 個測試節點、6 項 Web 功能**。盤點包含本機尚未提交的程式。節點數按程式建立的 ROS 2 節點名稱計算，實際啟動數量取決於執行模式。

| 執行方式 | 本專案建立的 ROS 2 節點 | 能做什麼 |
|---|---|---|
| `./start.sh` | 0 個 | 編輯場景、執行合成巡檢、離線編輯 Topic 設定 |
| `./start.sh --ros` | `mission_display` | 切換唯讀訂閱、監看遙測與路徑。停用場景及任務操作 |
| 單獨執行 `sitl_hold.py` | `sitl_hold` | 預設只讀。隔離的 SITL 教學可另行啟用定點目標發布 |
| 執行 ROS 2 測試腳本 | 各腳本建立 1 個測試節點 | 發布合成資料，供 Dashboard 驗證 |

啟動步驟見 [README](README.md)。技術選型見 [S09 調研](SURVEY.md)，整合順序見 [開發計畫](PLAN.md)。

## 1. 已實作的 ROS 2 節點

| 節點與原始碼 | 輸入、輸出與職責 | 已驗證範圍 |
|---|---|---|
| [`mission_display`](topics.py) | 掃描 ROS graph，依設定訂閱訊息、轉換資料並計算頻率。FastAPI 經 WebSocket 把快照送到瀏覽器，節點不發布飛控指令 | 合成 PX4、Odometry、PoseStamped、型別衝突、座標檢查、逾時與設定切換 |
| [`sitl_hold`](../sitl_hold.py) | 訂閱 PX4 位置與狀態。僅在教學發布模式發送 Offboard 心跳與定點目標。模式切換及起降由操作者負責 | 合成訊息下的定點與停止條件。X500 SITL 交接、時序與失聯測試待完成 |
| [`synthetic_telemetry`](tests/ros_smoke.py) | 發布 PX4 VehicleLocalPosition、VehicleStatus，從 WebSocket 讀回結果 | NED 轉 ENU、速度、模式、過期清除及拒絕任務請求 |
| [`topic_test_fixture`](tests/telemetry_fixture.py) | 發布標準里程計、兩條路徑、降落目標、電池、空影像及空點雲訊息 | 搭配 [瀏覽器測試](tests/topics.cjs) 驗證來源切換與設定存取。空訊息僅測接收頻率 |

### 資料流與執行邊界

實線表示已實作的資料流，虛線表示仍待完整 SITL 驗證的鏈路。兩種 Dashboard 模式擇一啟動。`sitl_hold` 是獨立教學程式，Web 不會啟動它。

```mermaid
flowchart LR
    UI["瀏覽器"] <-->|HTTP / WebSocket| API["FastAPI"]
    subgraph Demo["純 Web 示範"]
        SIM["場景、堆高機與任務狀態機"] <--> PLAN["2D A*"]
    end
    subgraph ROS["ROS 2 唯讀模式"]
        DISP["mission_display"]
    end
    API <-->|合成任務| SIM
    API -->|訂閱設定| DISP
    DISP -->|遙測快照| API
    TEST["synthetic_telemetry / topic_test_fixture"] -->|合成訊息| DISP
    PX4["Gazebo X500 + PX4 SITL"] <-.-> DDS["Micro XRCE-DDS Agent"]
    DDS -.->|遙測| DISP
    DDS -.->|位置與狀態| HOLD["sitl_hold"]
    HOLD -.->|教學模式的心跳與定點目標| DDS
```

## 2. 已實作的六項 Web 功能

下列功能共用前端與伺服器程序。Topic Manager 透過既有的 `mission_display` 訂閱資料，不另計節點。

| 功能 | 自研內容 | 主要程式 |
|---|---|---|
| Web Server | 提供 HTML、REST API、WebSocket 與模式隔離 | [server.py](server.py)、[app.js](static/app.js) |
| Mission Manager | 模擬起飛、巡檢、暫停、續飛、提前降落與事件紀錄 | [mission.py](mission.py) |
| Scene Editor | 新增、拖曳、刪除貨架、紙箱與牆壁，旋轉牆壁，匯出與載入場景 JSON | [editor.js](static/editor.js)、[mission.py](mission.py) |
| Dynamic Obstacle Simulator | 堆高機沿固定車道往返、啟停、調速與讓行 | [mission.py](mission.py) |
| A* Planner | 0.5 m 四鄰格點、固定高度平面繞行、封路懸停與路徑恢復 | [mission.py](mission.py) |
| Topic Manager | 依型別篩選、設定檔、訂閱切換、頻率與有效性監控 | [topics.js](static/topics.js)、[topics.py](topics.py) |

**驗證限制**　Web 模擬器直接讀取障礙物幾何。繞行成功只代表合成場景的規劃流程可用，尚未驗證相機感知、三維避障、AprilTag 閉環降落或實飛。

## 3. 更換開源方案時，哪些程式要改？

| 變更 | 處理方式 |
|---|---|
| 只有 Topic 名稱不同，型別、單位、原點和語意一致 | 在 Topic Manager 改名稱並匯出 [Profile](config/ros-enu.json) |
| 改用已支援的定位型別 | 選擇 VehicleLocalPosition、Odometry 或 PoseStamped。PoseStamped 不提供速度 |
| 型別未支援或欄位語意不同 | 在 [topics.py](topics.py) 擴充型別清單與轉換邏輯，或由上游節點轉成標準訊息 |
| 座標原點或軸向不同 | 先完成座標轉換與對時。現有 PX4 位置支援 NED 轉 ENU，其他定位、路徑與降落目標須共用 ENU 原點，尚無 TF2 自動對齊 |

目前沒有自訂 ROS 2 `.msg`。Dashboard 可沿用各方案的原生 Topic。相機與點雲目前只統計接收頻率，尚未渲染內容。

## 4. 開源元件與自研分工

| 領域 | 開源基礎或候選 | 團隊負責 | 狀態 |
|---|---|---|---|
| Web 與通訊 | FastAPI、Uvicorn、WebSocket、rclpy | 瀏覽器操作、訂閱管理、資料轉換與狀態顯示 | 已實作 |
| 飛行控制 | PX4、Micro XRCE-DDS Agent | Offboard 交接、指令時效與任務整合 | 已有教學範例，待 SITL |
| 模擬場景 | Gazebo | 模型管理、障礙物行為與故障情境 | 已有純 Web 模擬 |
| 定位與建圖 | OpenVINS、OctoMap 等候選 | 時間同步、座標轉換、定位品質與地圖介面 | 待選型與整合 |
| 導航 | EGO-Planner、MPPI 等候選 | 全域與局部路徑整合、可行性檢查 | 已有自研 2D A* 示範 |
| 降落 | AprilTag 偵測器 | 目標驗證、下降控制及目標遺失處置 | 已支援目標顯示 |
| 安全與驗證 | PX4 Failsafe、rosbag2、ULog | 伴飛端監控、事件對時、回放與績效統計 | 已有合成測試 |

## 5. 建議新增的節點

以下 12 項是候選職責，尚未建立為獨立 ROS 2 節點。P0 優先打通 SITL，P1 隨演算法選型整合，P2 補齊回歸測試工具。只有需要多方共用、獨立部署或獨立生命週期的轉接功能，才考慮拆成節點。

| 優先度 | 建議節點名稱 | 主要職責與既有程式關係 |
|---|---|---|
| P0 | `mission_manager_node` | 將 Web 示範狀態機延伸為可檢查任務條件、回報結果的任務管理器 |
| P0 | `offboard_controller_node` | 以 sitl_hold 為起點，處理控制權交接與軌跡時效 |
| P0 | `safety_monitor_node` | 監控定位、通訊及過期資料，記錄降級行為與 PX4 實際狀態 |
| P0 | `scene_manager_node` | 將編輯器操作同步至 Gazebo，管理場景模型 |
| P0 | `obstacle_simulator_node` | 在模擬世界中驅動堆高機等動態障礙物 |
| P1 | `vio_adapter_node` | 視選型轉換視覺里程計格式、時間與座標，供估測器使用 |
| P1 | `mapping_adapter_node` | 視選型統一建圖輸出，區分三維地圖與二維投影 |
| P1 | `planner_adapter_node` | 視選型區分顯示用路徑與帶時間的控制軌跡 |
| P1 | `precision_landing_node` | 整合降落目標、相對位置與閉環下降狀態 |
| P1 | `benchmark_node` | 計算定位誤差、碰撞、任務成功率與資源使用量 |
| P2 | `fault_injection_node` | 限隔離模擬環境，重現定位與通訊異常 |
| P2 | `data_recorder_node` | 協調 rosbag2、ULog 與任務事件的記錄和索引 |

**下一個驗證點**　以 Gazebo X500、PX4 SITL 和 XRCE 建立唯讀鏈路，對照同時段的 Dashboard、QGroundControl 與 ULog，核對訊息版本、座標、頻率及逾時行為。
