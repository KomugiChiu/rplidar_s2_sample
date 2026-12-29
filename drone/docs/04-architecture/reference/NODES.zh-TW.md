# 無人機 ROS 2 節點與資料流

**7 個自研節點已有初版，另有 1 個暫定轉接節點及 3 個測試工具。** 節點依模式啟動，數量不等於程序數。實線表示已測流程，虛線箭頭表示待接線或待選型，虛線框表示可能省略的節點。

![倉儲、任務與降落、診斷、遙測及方案選型](../../05-modules/dashboard/figures/node-flow-v2.zh-TW.png)

## 1. 節點與啟動方式

| 圖號與程式 | 啟動方式 | 已實作的資料流 |
|---|---|---|
| 01 [`scene_manager_node`](../../../web_mission_dashboard/warehouse_nodes.py) | `--warehouse` 或 `--gazebo` | 同一節點管理靜態物件與堆高機，保留三個場景 Topic。可單向同步 Gazebo |
| 02 [`mission_manager_node`](../../../web_mission_dashboard/mission_nodes.py) | 同上 | 接收 Web 操作，推進合成巡檢，發布任務狀態、里程計與降落誤差 |
| 03 [`precision_landing_node`](../../../web_mission_dashboard/mission_nodes.py) | 同上 | 獨立檢查對位，回覆單次下降許可。尚無影像辨識或水平修正 |
| 04 [`fault_injection_node`](../../../web_mission_dashboard/fault_injection.py) | 隔離測試程序 | 只在 /warehouse/test/odom 產生中斷及錯誤座標系，不改任務資料 |
| 05 [`safety_monitor_node`](../../../web_mission_dashboard/safety_monitor.py) | 獨立程序 | 訂閱 /warehouse/odom，發布 /warehouse/safety。內含 Benchmark，統計樣本、無效值、中斷次數和最大接收間隔 |
| 06 [`dashboard_bridge_node`](../../../web_mission_dashboard/topics.py) | `--ros` | 原 mission_display，唯讀遙測與訂閱管理。[伺服器](../../../web_mission_dashboard/server.py) 可依同一份 Profile 管理獨立 rosbag2 程序 |
| 07 [`offboard_controller_node`](../../../sitl_hold.py) | 單獨執行 sitl_hold.py | 保留教學 CLI，預設唯讀。定點發布限明確啟用的 SITL 模式，未接 Web 任務 |
| 暫定 `interface_adapter_node` | 未建立 | 先檢查原生介面及 remap。只有選定方案仍需要共用資料轉換時才新增 |

不帶參數的 `./start.sh` 使用純 Web 模擬，沒有 ROS 節點。倉儲模式的 01 至 03 在同一程序中執行。02 決定何時要求下降，03 可獨立替換或停用以驗證失去回覆時的行為。詳細契約見[倉儲啟動與測試](../../05-modules/mission-manager/reference/WAREHOUSE.zh-TW.md)。

### 測試工具

| 測試節點 | 輸入與輸出 | 檢查項目 |
|---|---|---|
| [`synthetic_telemetry`](../../../web_mission_dashboard/tests/ros_smoke.py) | 發布 PX4 VehicleLocalPosition、VehicleStatus，從 WebSocket 讀回結果 | NED 轉 ENU、速度、模式、過期清除及拒絕任務請求 |
| [`topic_test_fixture`](../../../web_mission_dashboard/tests/telemetry_fixture.py) | 發布標準里程計、兩條路徑、降落目標、電池、空影像及空點雲訊息 | 搭配 [瀏覽器測試](../../../web_mission_dashboard/tests/topics.cjs) 驗證來源切換與設定存取。空訊息僅測接收頻率 |
| [`warehouse_smoke`](../../../web_mission_dashboard/tests/warehouse_smoke.py) | 讀回 ROS 2 訊息和 Gazebo 世界狀態 | 已通過無畫面整合測試 |

## 2. 已實作的 Web 功能

下列功能共用前端與伺服器程序。Topic Manager 透過`dashboard_bridge_node` 訂閱資料，不另計節點。

| 功能 | 自研內容 | 主要程式 |
|---|---|---|
| Web Server | 提供 HTML、REST API、WebSocket 與模式隔離 | [server.py](../../../web_mission_dashboard/server.py)、[app.js](../../../web_mission_dashboard/static/app.js) |
| Mission Manager | 模擬起飛、巡檢、暫停、續飛、提前降落與事件紀錄 | [mission.py](../../../web_mission_dashboard/mission.py) |
| Scene Editor | 新增、拖曳、刪除貨架、紙箱與牆壁，自訂尺寸與角度、禁飛區、航點、復原、場景庫與 JSON | [editor.js](../../../web_mission_dashboard/static/editor.js)、[mission.py](../../../web_mission_dashboard/mission.py) |
| Dynamic Obstacle Simulator | 堆高機沿固定車道往返、啟停、調速與讓行 | [mission.py](../../../web_mission_dashboard/mission.py) |
| A* Planner | 0.5 m 四鄰格點、分段調高、平面繞行、封路懸停與路徑恢復 | [mission.py](../../../web_mission_dashboard/mission.py) |
| 3D 倉庫 | 共用場景、航跡及航點高度，支援 WebGL2 與 SVG | [world.js](../../../web_mission_dashboard/static/world.js) |
| Node Manager | 共用 dashboard_bridge_node 或 scene_manager_node 探索端點、服務、QoS 及直接連線，不建立額外節點 | [node_manager.py](../../../web_mission_dashboard/node_manager.py)、[nodes.js](../../../web_mission_dashboard/static/nodes.js) |
| Topic Manager | 依型別篩選、設定檔、訂閱切換、頻率與有效性監控 | [topics.js](../../../web_mission_dashboard/static/topics.js)、[topics.py](../../../web_mission_dashboard/topics.py) |

**驗證限制**　Web 模擬器直接讀取障礙物幾何。繞行成功只代表合成場景的規劃流程可用，尚未驗證相機感知、三維避障、AprilTag 閉環降落或實飛。

## 3. 更換開源方案時，哪些程式要改？

| 變更 | 處理方式 |
|---|---|
| 只有 Topic 名稱不同，型別、單位、原點和語意一致 | 在 Topic Manager 改名稱並匯出 [Profile](../../../web_mission_dashboard/config/ros-enu.json) |
| 改用已支援的定位型別 | 選擇 VehicleLocalPosition、Odometry 或 PoseStamped。PoseStamped 不提供速度 |
| 型別未支援或欄位語意不同 | 在 [topics.py](../../../web_mission_dashboard/topics.py) 擴充型別清單與轉換邏輯，或由上游節點轉成標準訊息 |
| 座標原點或軸向不同 | 先完成座標轉換與對時。現有 PX4 位置支援 NED 轉 ENU，其他定位、路徑與降落目標須共用 ENU 原點，尚無 TF2 自動對齊 |

目前沒有自訂 ROS 2 `.msg`。Dashboard 可沿用各方案的原生 Topic。相機、點雲、雷射和 IMU 可切換限速預覽。各分頁共享訂閱，見 [效能設定](../../08-operations/reference/README.md#效能設定)。

## 4. 開源元件與自研分工

| 領域 | 開源基礎或候選 | 團隊負責 | 狀態 |
|---|---|---|---|
| Web 與通訊 | FastAPI、Uvicorn、WebSocket、rclpy | 瀏覽器操作、訂閱管理、資料轉換與狀態顯示 | 已實作 |
| 飛行控制 | PX4、Micro XRCE-DDS Agent | Offboard 交接、指令時效與任務整合 | 已有教學範例，待 SITL |
| 模擬場景 | Gazebo | 模型管理、障礙物行為與故障情境 | 已驗證 Web 至 Gazebo 盒狀障礙物同步 |
| 定位與建圖 | OpenVINS、OctoMap 等候選 | 時間同步、座標轉換、定位品質與地圖介面 | 待選型與整合 |
| 導航 | EGO-Planner、MPPI 等候選 | 全域與局部路徑整合、可行性檢查 | 已有自研 2D A* 示範 |
| 降落 | AprilTag 偵測器 | 目標驗證、下降控制及目標遺失處置 | 已支援目標顯示及合成下降許可，待接偵測器 |
| 安全與驗證 | PX4 Failsafe、rosbag2、ULog | 伴飛端監控、事件對時、回放與績效統計 | 已有合成測試 |

## 5. 驗證範圍與後續工作

- 倉儲模擬已完成五階段任務，單次約 61 秒。另測試降落回覆缺失、暫停後舊回覆失效、恢復下降及重設。
- 隔離測試以原生 remap 接入故障資料，確認診斷與統計恢復。監控只發布診斷，尚未觸發任務中止或飛控保護。
- 唯讀模式已錄製合成 /odom 並用 ros2 bag info 核對 61 筆。回放、跨來源對時與回歸報告待開發。
- Offboard 已用合成訊息測試模式退出、逾時、座標重設與無效定位。X500、XRCE、實際交接與 SAF-001 至 SAF-006 待 SITL 驗證。詳見[分期計畫](../../01-overview/reference/PLAN.md)。

在本目錄安裝好 Node.js、@napi-rs/canvas、Noto Sans CJK TC 與 DejaVu Sans Mono 後，執行 `node docs/render-flow.cjs` 可重新產生流程圖。
