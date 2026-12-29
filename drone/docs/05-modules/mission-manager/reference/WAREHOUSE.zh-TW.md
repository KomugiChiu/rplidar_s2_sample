# 倉儲場景與動態障礙物

這三個 ROS 2 Jazzy 節點共用一個 Dashboard 程序，與 PX4 無關。場景設定由 Web 管理，Gazebo 是選用的單向同步目標。每個世界只啟動一個管理程序。

| 節點 | 職責 | 發布介面 |
|---|---|---|
| `scene_manager_node` | 管理已驗證的場景，將每次編輯轉成靜態模型與 RViz 標記 | `/warehouse/static`，visualization_msgs/MarkerArray，Reliable、Transient Local，深度 1 |
| 同一個 `scene_manager_node` | 共用 [Forklift 運動模型](../../../../web_mission_dashboard/mission.py)，計算堆高機往返、讓行、暫停與重設 | `/warehouse/forklift/pose`，geometry_msgs/PoseStamped 及 `/warehouse/forklift/marker`，visualization_msgs/Marker，約 20 Hz |
| `mission_manager_node` | 推進任務與提出降落請求 | /warehouse/mission/status (String)、/warehouse/mission/phase (String)、/warehouse/odom (Odometry)、/warehouse/landing/error (Vector3Stamped) |
| `precision_landing_node` | 檢查誤差並回傳許可 | /warehouse/landing/approved (Vector3Stamped) |

[兩個任務相關節點](../../../../web_mission_dashboard/mission_nodes.py) 以 ROS 訊息交換資料。正常任務最後階段使用模擬 TAG 與機體的水平差及當前高度。座標系須為 warehouse，水平距離不超過 0.10 m，高度須有限且大於零。回覆須與請求內容及時間戳一致，送出後 0.25 秒內只允許推進一次下降。無有效回覆時維持高度並重送。手動提前降落及純 Web 模式沿用原本的模擬流程，不經此檢查。

[節點程式](../../../../web_mission_dashboard/warehouse_nodes.py) 由 [伺服器](../../../../web_mission_dashboard/server.py) 啟動。三個節點透過程序內的場景狀態協調，使用主機單調時鐘推進，無須網路往返來決定下一步。ROS 訊息使用節點時鐘，frame 為 `warehouse`，單位公尺，X 向東、Y 向北、Z 向上。堆高機位置為模型中心。靜態標記每次以 DELETEALL 和完整清單更新，請專用此 Topic。

Odometry 的姿態使用 ENU 偏航四元數。twist 依子座標 demo_drone 表示，線速度為前、左、上 m/s，偏航角速度為 rad/s。status 保留原有狀態與中文階段，phase 與 Web 共用 ready、takeoff、cruise、dwell、blocked、paused、return、approval、descent、landing（提前降落）、done、aborted、fault。

## 啟動

在 web_mission_dashboard 目錄操作。每個終端先載入同一個模擬環境，請選未被使用的本機 ROS domain 與 Gazebo partition。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=107 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=wmd_107 GZ_IP=127.0.0.1
```

**僅 ROS 2**　需有 rclpy、geometry_msgs、visualization_msgs、nav_msgs 和 std_msgs。執行 `./start.sh --warehouse --port 8082`。在 RViz2 設定 Fixed Frame 為 warehouse，加入上表的 MarkerArray 與 Marker。靜態訂閱設為 Transient Local。

**含 Gazebo Harmonic**　需有 Gazebo Sim、Gazebo Transport 13 和 Msgs 10 的 Python 綁定，並確保 Python 可匯入 `gz.transport13`、`gz.msgs10`。在第一個終端啟動專用世界。

```bash
gz sim -s -r config/warehouse.sdf
```

第二個終端使用以下指令，取代上面的僅 ROS 2 啟動方式。

```bash
./start.sh --gazebo --port 8082
```

開啟 http://127.0.0.1:8082 。編輯器增刪、移動、旋轉及匯入場景時會同步。按開始任務後堆高機才會往返，取消勾選即可停住。瀏覽器顯示同步狀態。若 Gazebo 服務不可用，Web 示範會繼續，背景會重試。結束時分別停止 Web 及專用世界。

## 同步邊界

- [Gazebo 轉接程式](../../../../web_mission_dashboard/warehouse_gz.py) 只操作 [warehouse 世界](../../../../web_mission_dashboard/config/warehouse.sdf)。**所有 wmd_ 開頭的模型均由此程序管理**，初次連線會清除並重建同名前綴的模型。請勿在共用世界使用這個前綴。關閉 Web 不會清空 Gazebo。
- 使用 Gazebo Transport 的 scene/info、create/blocking、remove/blocking、set_pose/blocking。需要支援這些服務的 Harmonic 版本。服務成功表示已接受同步，實際位置應另看 pose/info。請保持世界運行，Web 時鐘不跟隨 Gazebo 暫停或倍率。
- 貨架、紙箱、牆壁與堆高機採盒狀碰撞體，高度分別為 2.5、1、3、2.1 m。堆高機長 2.5 m、寬 1.5 m，沿 X=11、Y=1.5 至 8.5 往返。直接設定模型位姿，沒有輪胎或煞車動力學。
- Web 的無人機與 A* 仍使用合成場景。沒有建立 Gazebo 無人機、發布 PX4 指令或從感測器推算障礙物。這三個模式與 --ros 唯讀模式互斥。

## 重跑驗證

只在獨立測試世界使用。啟動上述 Gazebo 伺服器後，以 `./start.sh --gazebo --port 18082` 啟動全新 Dashboard，再於相同環境執行 `.venv/bin/python tests/warehouse_smoke.py`。測試會改動場景並啟動合成任務，請勿同時操作。測試程式暫時建立 `warehouse_smoke` 節點。

本次以隔離解壓的 Gazebo Sim 8.16、ROS 2 Jazzy 與無畫面 gzserver 驗證。從 ROS graph 核對場景發布者，讀取靜態 MarkerArray 及堆高機 PoseStamped，並用 Gazebo scene/info 核對模型清單與尺寸、pose/info 核對即時位置。已測牆壁新增、移動、90° 旋轉、刪除、堆高機移動、暫停及重設。


### 啟動方式的差異

- 直接呼叫 Gazebo Sim 8.16 原生伺服器入口，連續 3 次通過，未見索引錯誤。本機沒有安裝 gz 命令，測試使用暫存函式庫，以上 CLI 寫法供完整安裝環境使用。
- 替代方式為 `ros2 run ros_gz_sim gzserver --ros-args -p world_sdf_file:="$PWD/config/warehouse.sdf"`。5 次功能測試均通過，當中 2 次出現 EntityComponentManager 實體索引錯誤，原因尚待釐清。

## 診斷與故障測試

安裝 diagnostic_msgs 後，在另一個相同 ROS 環境的終端執行 `.venv/bin/python safety_monitor.py`，以 `ros2 topic echo /warehouse/safety` 觀察。首次接收前為 waiting，其後座標系錯誤或位置非有限值為 invalid，接收間隔達 0.30 秒為 stale，正常為 ok。統計留在記憶體，重啟會清空。

關閉同一 domain 的其他程序後，執行 `bash tests/architecture.sh`。腳本使用本機 domain 107，將監控輸入 remap 到 /warehouse/test/odom。每六秒模擬一次斷訊和錯誤座標系。測試同時檢查無降落回覆時維持高度、舊回覆失效、恢復、重設與診斷計數。此測試不需要 Gazebo 或 PX4。
