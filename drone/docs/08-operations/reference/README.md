# Web Mission Dashboard

[節點流程圖 PNG](../../05-modules/dashboard/figures/node-flow-v2.zh-TW.png) · [倉儲 ROS 2 與 Gazebo 啟動](../../05-modules/mission-manager/reference/WAREHOUSE.zh-TW.md) · [自研節點與開源分工](../../04-architecture/reference/NODES.zh-TW.md) · [開發計畫](../../01-overview/reference/PLAN.md) · [操作畫面 PNG](../../05-modules/dashboard/figures/dashboard.zh-TW.png)

## 選擇執行模式

預設為純 Web。載入 ROS 2 Jazzy 後，可選 `--warehouse` 執行場景、任務及精準降落三個節點，或用 `--gazebo` 加上模型同步。`--ros` 只監看遙測。三個選項互斥。

唯讀模式可選擇錄製。在已載入 rosbag2 的終端執行 `./start.sh --ros --profile config/ros-enu.json --record-dir /tmp/warehouse-run-01`。請指定尚不存在的目錄。錄製期間固定啟動時的 Topic 清單，頁面顯示程序狀態。Ctrl+C 結束後以 `ros2 bag info /tmp/warehouse-run-01` 確認實際訊息數。Web 面板支援本機合成任務回放，不能讀取 rosbag2。

## 本機展示

在本目錄執行 `./start.sh`，瀏覽器開啟 http://127.0.0.1:8080 。需要 Python 3.12 與 venv。首次啟動會在本目錄建立 .venv 並安裝 requirements.txt，需要連網。連接埠衝突時可用 `./start.sh --port 8090`。Ctrl+C 關閉。

預設場景按「開始任務」後，無人機升到 1.5 m，依序前往 A、B 與 TAG。飛行時間隨繞行和等待而改變。可以暫停、繼續、提前降落。暫停或結束後可重設，保留已編輯的場景。不同分頁共用伺服器狀態，重新整理不會重設任務。

### 效能設定

按右上角「效能設定」直接切換。設定儲存在各分頁的 sessionStorage，重新整理和重連會沿用。選擇「自訂」可從現有值微調。數據和測試方式見 [效能實測](../../09-validation/benchmarks/reference/PERFORMANCE.zh-TW.md)。

| 模式 | 主圖上限 | 狀態傳輸 | 倉庫視圖 | ROS 選用資料 |
|---|---:|---:|---|---|
| 省電 | 5 FPS | 2 Hz | 2D，不內插，隱藏航跡，關閉趨勢圖與節點定時掃描 | 路徑、降落目標 |
| 標準（預設） | 15 FPS | 10 Hz | 2D，動畫內插 | 加入雷射掃描，預覽上限 5 Hz |
| 展示 | 30 FPS | 20 Hz | 3D，動畫內插 | 要求所有已綁定的選用資料，預覽上限 10 Hz |
| 自訂 | 1–60 FPS | 1–20 Hz | 2D / 3D、動畫、航跡、路徑、占用格與膨脹範圍 | 逐項切換，預覽 1–10 Hz，受狀態傳輸上限限制 |

- **量測**　開啟面板或勾選「常駐效能列」可查看伺服器程序 CPU（每邏輯核心 100%）、RSS、主圖更新次數與主 WebSocket 接收的 UTF-8 訊息大小。KiB/s 不含網路標頭、其他連線或 HTTP，也未扣除傳輸壓縮。FPS 統計主圖自動更新與主動編輯重繪，靜止時可為 0，與螢幕刷新率不同。編輯、連線恢復及重要狀態改變可立即重畫。
- **分頁與共用任務**　降低傳輸頻率會增加畫面延遲，特別是位置失效提示。分頁隱藏時主連線降到 1 Hz，停止選用訂閱需求與畫面更新。這些設定不改變合成任務時鐘、規劃、飛控或外部節點。
- **錄製任務回放**　這個開關由合成任務所有分頁共用，預設開啟。切換模式不會變更它。關閉即停止取樣，保留現有幀，恢復時切開趨勢線與航跡，不跨缺口計算加速度。重設任務清除回放但保留開關，重啟伺服器恢復預設。獨立 rosbag2 仍錄製原 Profile。
- **ROS 2 唯讀**　先在「Topic Manager」綁定來源，再在「效能設定」選擇接收項目。每個已設定的定位、飛行模式、電池來源常駐。其他來源由各分頁提出需求，面板顯示各功能需求頁數及共用訂閱總數。相同 Topic 與型別共用一份 DDS 訂閱。關閉後該頁停止接收選用內容，最後一頁離開後等待 3 秒釋放，期間重新開啟會沿用訂閱。開啟 Node Manager 或飛行分析不會自行要求所有資料。此功能僅管理 Dashboard 的訂閱，不修改 Gazebo 或 ros_gz_bridge 設定。
- **預覽限制**　感測器卡片位於主圖下方。雷射最多 720 點，點雲為最多 600 點的 XYZ 斜投影（FLOAT32），IMU 顯示最近 120 筆取樣加速度。原始影像縮至 160 × 120 以內，支援 RGB/BGR、RGBA/BGRA 8 位元及單色 8 位元。16UC1 / mono16 按毫米、32FC1 按公尺顯示灰階深度。前視 CompressedImage 接受 JPEG / PNG，單張上限 375 KiB。影像與點雲在 ROS 端仍須接收完整訊息。預覽採原始感測器軸向，不作 TF 對齊或避障輸入。

### 相機頻寬與 JPEG

[ros-enu.json](../../../web_mission_dashboard/config/ros-enu.json) 使用 `/camera/image_raw/compressed`（CompressedImage），不會自動退回原始影像。既有 Profile 需在 Topic Manager 另選壓縮來源。請在兩端載入 Jazzy 並使用相同 ROS domain。

1. 已有 JPEG 發布者時直接使用。只有原始影像時，在**相機所在主機**的本目錄執行 `.venv/bin/python camera_relay.py`。需安裝 requirements.txt（含 Pillow）與 ROS 2 sensor_msgs。請勿與同名壓縮發布者並用。此選用節點只在有訂閱者時讀取本機原圖，輸出最高 640 × 480、10 Hz、Q70 的 JPEG，保留來源 header。若改在接收端執行，原圖仍會跨網路。
2. Dashboard 端執行 `./start.sh --ros --profile config/ros-enu.json`。在效能設定勾選前視相機。原圖僅供本機相容測試，可明確選擇 [ros-enu-raw.json](../../../web_mission_dashboard/config/ros-enu-raw.json)。
3. 網頁預覽固定使用 JPEG，最大 160 × 120。省電 Q40、標準 Q55、展示 Q70。選「自訂」後可調 Q10–100。不同分頁可使用不同品質。滑桿控制 Dashboard 到瀏覽器的編碼，不會改動其他 ROS 發布者或 rosbag2。高品質重編無法還原上游壓縮損失。深度只傳灰階預覽，不能用於測距，原始深度 Topic 不受影響。

### 飛行分析與任務回放

[飛行分析畫面範例](../../05-modules/dashboard/figures/flight-analysis.png) · 合成倉庫任務，第 36.40 秒的航跡與飛行資料。

按上方「飛行分析」開啟面板。回放期間伺服器會繼續執行任務。「暫停回放」只停住檢視畫面。若要暫停模擬，請關閉面板並按主畫面的「暫停」。

- **即時效能**　每約 0.5 秒更新伺服器程序的 CPU 使用率（單核心為 100%）、Linux 常駐記憶體、分析 API 往返時間和最近一次路徑規劃耗時。規劃計時包含各段 A* 搜尋和航程估算，不含背景格點準備。API 往返包含接收和解析回應的時間。
- **ROS 2**　倉庫和 Gazebo 模式顯示 `/warehouse/odom` 接收頻率與狀態。`--ros` 唯讀模式顯示已訂閱的 Topic 及程序效能，不提供合成任務回放。資料沿用現有訂閱。
- **五項趨勢**　高度、三維速率、加速度大小（相鄰速度向量差除以任務時間差）、ENU 偏航角與水平淨距。淨距從機體中心量到最近的障礙物、堆高機或禁飛區原始邊界，未扣除 0.65 m 規劃裕度。各曲線自動縮放。手動中斷軌跡會使加速度出現尖峰，同一時刻無法估算時顯示「—」。
- **回放操作**　點選曲線、拖曳時間軸或按「上一幀」「下一幀」查看當時的場景、航跡、機頭方向與堆高機。播放速度支援 0.5×、1×、2×、4×。按「回到即時」追蹤最新位置。面板頂端的效能數字一直顯示即時值。
- **保存範圍**　從伺服器記憶體讀取本次合成任務。約每 0.1 秒記錄一次，切換階段或更換場景時另記。最多保留 6,000 幀、32 版場景，超量時移除最早的資料。重連或重新整理後可取回，重設任務或重啟伺服器會清空。面板關閉或分頁隱藏時停止輪詢，若已開啟錄製則繼續取樣。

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

- [地圖](../../../web_mission_dashboard/static/map.js) 共用 ENU 座標換算，分開更新底圖、占用格、物件與航跡。模擬中的機體和堆高機使用 `requestAnimationFrame` 在兩筆已收到的狀態之間內插，時間窗 90 ms，依設定限制更新率。分頁隱藏或 Node Manager 遮住畫面時暫停模擬地圖繪製，任務與遙測繼續，恢復時跳至最新位置。系統偏好減少動態效果、停頓或狀態切換時直接採用最新值。ROS 唯讀定位與儀表不做內插。
- [3D 視圖](../../../web_mission_dashboard/static/world.js) 保留機體、堆高機和未變動的占用格網格。[事件面板](../../../web_mission_dashboard/static/events.js) 僅在事件或搜尋條件更新時重畫。
- 瀏覽器使用 `/ws?delta=1&managed=1`，每次連線第一筆為完整快照，後續依頂層欄位取代，空物件代表沒有變動。明確收到 `null` 表示清除該值。原有 `/ws` 仍逐筆傳送完整快照及最多五筆摘要。
- 在獨立的全新示範伺服器執行 `DASHBOARD_URL=http://127.0.0.1:18080 node tests/frontend.cjs`。需要 Playwright 與 Chromium。測試會啟動及重設模擬任務，驗證靜態圖層、事件搜尋、CSV、重連與窄螢幕。

## PX4 接入前的模擬流程

- [連續碰撞檢查](../../../web_mission_dashboard/clearance.py) 在 A* 擴展、非格點重新起步和每次模擬移動時檢查線段。旋轉矩形轉入物件座標裁切，多邊形計算航段到各邊的最短距離。觸及膨脹邊界即拒絕。編輯預覽、套用、格點與航段共用判定。靜態物件依公尺格索引，線上編輯在背景預算占用格和相鄰格連線，套用前再檢查場景版本與當前機位。
- [軌跡與模擬飛控](../../../web_mission_dashboard/flight.py) 以三次平滑速度曲線加減速。同方向格點合成直線段，轉角及穿越車道前後停穩。水平上限取航點設定，升降 0.5 m/s，平移加速度 2 m/s²、加加速度 8 m/s³。航向先走最短角，限速 90°/s、角加速度 180°/s²、角加加速度 720°/s³。預估時間含轉向和加減速。
- [任務](../../../web_mission_dashboard/mission.py) 可注入實作 FlightInterface 的物件。advance 回傳 ENU 位姿、速度、航向與角速度，hold 清除進行中的指令。MockFlight 沒有質量、推力、風場或回授誤差。正常航段才套用運動限制。暫停、手動返航、提前降落、編輯場景與故障會直接中斷軌跡。
- 行進中保留目前直線段，堆高機對此段讓行，A* 可更新後續路徑。此設定不能驗證遇到不讓行障礙物的煞停能力。外部感測器和更完整的情境請見 [外部模擬物件與開源方案](../../05-modules/obstacle-avoidance/reference/EXTERNAL_SIMULATION.zh-TW.md)。
- 起飛完成後，在巡檢或暫停時按「返航」會略過剩餘巡檢點，重新規劃至 TAG (20, 2)，封路則等待。返航途中重送相同請求會保留略過紀錄、暫停狀態與既有軌跡。按「提前降落」會在目前位置下降並中止。正常降落在 ROS 倉庫模式需要逐步核准，缺少核准維持高度。
- 模擬更新間隔超過 300 ms、回覆非有限值、越界或移動超限會進入 fault，保留最後有效位置並記錄原因。需重設再開始。此機制僅作用在本機模擬，獨立的 ROS Safety Monitor 仍為唯讀。

## 模型限制

伺服器採 0.5 m 四鄰格點 A*。矩形沿自身兩軸向外膨脹 0.65 m，多邊形依最近邊界距離判斷。高度只用於合成航跡和模型顯示，規劃時所有障礙物與禁飛區都阻擋整條垂直空間。未串接感測器、三維避障或飛控。3D 使用本機 Three.js 0.160.1，無 WebGL2 時使用 SVGRenderer。套件與 MIT 授權位於 `static/vendor/`，兩個範例模組已改為相對匯入。

[2D 航點與占用格](../../05-modules/dashboard/figures/workspace-2d.png) · [3D 倉庫視圖](../../05-modules/dashboard/figures/workspace-3d.png)

![倉儲巡檢](../../05-modules/dashboard/figures/dashboard.zh-TW.png)

## Node Manager

在右上角按「Node Manager」查看目前 ROS 2 domain 探索到的節點。這個面板唯讀，不會啟停節點、呼叫服務或送出飛控指令。

| 啟動方式 | 探索來源 | 資料狀態 |
|---|---|---|
| `./start.sh` | 純 Demo 不初始化 ROS 2 | 顯示未連接，沒有虛構節點 |
| `./start.sh --warehouse` 或 `--gazebo` | 借用 scene_manager_node | 另訂閱 /warehouse/odom，檢查 warehouse 座標、有效值、頻率及 300 ms 逾時 |
| `./start.sh --ros` | 借用 dashboard_bridge_node | 使用 Topic Manager 已選定的訂閱及各自的逾時設定 |

- **清單**　按完整節點名稱或命名空間搜尋。已探索代表 Graph 可見，不保證節點工作正常。同名節點顯示數量並合併端點。曾看見、後來未探索到的名稱標為已離線，關閉面板會清除歷史。DDS 探索及離線判定可能延遲。
- **節點詳情**　列出 Publisher、Subscriber、Service、訊息型別，以及 Topic 端點的可靠性與持久性。預設隱藏 /rosout 和 /parameter_events，可勾選「顯示系統 Topic」。
- **連線拓撲**　以所選節點為中心列出發布者 → Topic → 訂閱者。點選相鄰節點可繼續探索。只比對名稱和型別，不推定 QoS 相容或訊息確實送達。
- **資料狀態**　顯示接收頻率與等待資料、收到資料、資料無效或資料逾時。量測來自儀表板的訂閱，無法區分同一 Topic 的不同發布者。未監測的端點不判定健康狀態。
- [node_manager.py](../../../web_mission_dashboard/node_manager.py) 與 [nodes.js](../../../web_mission_dashboard/static/nodes.js) 使用獨立的 /ws/nodes 連線。啟用定時掃描時，面板每 2 秒要求掃描，可手動更新。多個分頁共用 2 秒探索快取。關閉面板或隱藏分頁後停止要求掃描，倉庫里程計訂閱仍持續接收。
- 端點名稱或型別變動時重新查詢該 Topic 對應方向的 QoS。若名稱、型別等不變而只有 QoS 或同名端點數量改變，可能要等到 30 秒快取到期後的下一次掃描。拓撲未變時只更新資料狀態，詳見 [CPU 測試與限制](../../09-validation/benchmarks/reference/NODE_PERFORMANCE.zh-TW.md)。

## Topic Manager

[五項開源專案調研與介面選型](../../02-research/reference/SURVEY.md) · [設定檔範例](../../../web_mission_dashboard/config/ros-enu.json) · [實際畫面](../../05-modules/dashboard/figures/topic-manager.zh-TW.png)

- 示範模式可在頁首開啟 Topic Manager，離線編輯、載入、匯出 JSON。場景 JSON 與 Topic 設定分開保存。離線模式不會連接 ROS。
- `--ros` 模式需先載入 Jazzy，使用與目標系統相同的 ROS_DOMAIN_ID。執行 `./start.sh --ros --port 8081`，開啟 http://127.0.0.1:8081 。已安裝相容 px4_msgs 時預設訂閱 /lab_x500/fmu/out/ 下的 vehicle_local_position 與 vehicle_status，自動附加 MESSAGE_VERSION 尾碼。沒有 PX4 訊息套件時預設使用 /odom。
- 按「重新掃描」讀取 ROS graph，包含尚未有發布者的訂閱。清空名稱查看相容候選，也可輸入完整名稱。定位必填，其餘清空即可停用。確認型別、座標與機體來源後按「套用訂閱」。目前只綁定 127.0.0.1，禁止任務與場景操作，沒有飛控輸出。
- 所有分頁共用 Profile，顯示需求分開設定。切換會清空舊資料和軌跡。其他分頁先更新時，請重新掃描取得新設定。匯出包含目前草稿。載入後確認才套用。重啟以 `./start.sh --ros --profile config/ros-enu.json --port 8081` 指定檔案。範例假定座標系 odom，請按實際來源調整。

| 功能 | 支援訊息 | 逾時與顯示 |
|---|---|---|
| 定位 | PX4 VehicleLocalPosition、Odometry、PoseStamped | 0.3 秒。PoseStamped 無速度。保留近 600 個航跡點 |
| 模式 | PX4 VehicleStatus | 1.5 秒。原始 nav_state |
| 全域、局部路徑 | nav_msgs/Path | 10、2 秒。各最多顯示 300 點 |
| 電池 | BatteryState、PX4 BatteryStatus | 5 秒。有效比例轉成百分比 |
| 前視、深度、點雲 | Image、CompressedImage（前視）、PointCloud2 | 2 秒。限速預覽 |
| 雷射、IMU | LaserScan、Imu | 1 秒。俯視圖與加速度趨勢 |
| 地圖、診斷 | OccupancyGrid、DiagnosticArray | 60、5 秒。顯示尺寸與解析度、診斷摘要 |
| 降落目標 | PoseStamped | 1 秒。以紫圈顯示水平位置 |

標準定位與路徑資料需為同一 ENU 原點、單位公尺，header.frame_id 需符合設定。PX4 NED 轉為 ENU，設定欄只為其局部原點命名，沒有 TF2 對齊或 EKF 重設偵測。請勿直接將 map、odom 或相機 frame 混用。資料過期依主機接收時間判斷。QoS 使用 sensor data。長時間不重發的路徑會隱藏。本介面限監看用途。

## 重跑測試

在本目錄執行。ROS 測試使用無其他節點的本機 domain。完整合成任務會自建監控節點、檢查轉向、機體速度、階段和診斷。architecture.sh 另用 domain 107 測故障。

```bash
.venv/bin/python -m unittest discover -s tests -v
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=142 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
PYTHONPATH="$PWD:$PYTHONPATH" .venv/bin/python tests/flight_ros.py
bash tests/architecture.sh
```

各使用一個全新的示範伺服器（`.venv/bin/python server.py --port 18080`），以 Playwright 執行 `node tests/planning.cjs` 驗證複雜場景與並行編輯，或執行 `node tests/analysis.cjs` 驗證飛行分析、逐幀、倍速、重連、重設和手機版。可透過 `DASHBOARD_URL` 指定網址。對應的 ROS 測試使用 `node tests/analysis.cjs warehouse` 與 `node tests/analysis.cjs ros`。

在乾淨的展示伺服器上用 Playwright 執行 `DASHBOARD_URL=http://127.0.0.1:8080 node tests/return.cjs` 可驗證手機返航與提前降落。

- 在此目錄執行 `.venv/bin/python -m unittest discover -s tests -v`，檢查繞行、封路恢復、編輯限制與五種堆高機速度。
- 編輯器測試依下列瀏覽器測試環境另開全新的 18080 伺服器，執行 `node tests/editor.cjs`。

- 瀏覽器測試需要 Node.js 可載入 playwright 並已安裝 Chromium，也可用 CHROME_BIN 指定瀏覽器。新開 `./start.sh --port 18080`，另一終端執行 `node tests/browser.cjs`。會重寫 PNG。
- ROS 測試僅限無其他節點的隔離環境。兩個終端都先載入 Jazzy、px4_msgs 並執行 `export ROS_DOMAIN_ID=107 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`。一端執行 `./start.sh --ros --port 18081`，另一端執行 `.venv/bin/python tests/ros_smoke.py`。測試會發布合成遙測，檢查座標、速度、模式、逾時和 HTTP 403。

- Topic Manager 整合測試沿用以上隔離環境與伺服器。另開同環境終端執行 `.venv/bin/python tests/telemetry_fixture.py`，再執行 `node tests/topics.cjs`。確認訂閱切換、座標不符、型別衝突與設定匯出，需要截圖時設定 TOPIC_SHOT 輸出路徑。測試後關閉合成節點與伺服器。
