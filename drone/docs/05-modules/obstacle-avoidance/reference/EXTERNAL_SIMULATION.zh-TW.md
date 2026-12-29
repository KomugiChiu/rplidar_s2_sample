# 倉儲無人機需要模擬的外部物件

第一個可驗收的情境是「無人機沿走道前進，前方出現紙箱，LiDAR 量到距離，規劃器據此停下或繞行」。先用固定紙箱驗證座標和距離，再換成移動堆高機。第二個情境是下視相機辨識降落標記，在遮住標記時停止下降。

目前 [倉庫節點](../../mission-manager/reference/WAREHOUSE.zh-TW.md) 可同步貨架、紙箱、牆與堆高機，機體位姿由 [MockFlight](../../../../web_mission_dashboard/flight.py) 合成。A* 直接讀場景，降落誤差直接由座標計算。**下列感測器與處理流程是待開發項目**。頻率、解析度與容許誤差是建議的模擬測試起點，日後依選定硬體調整。

## 先建立共同基礎

1. 在 Gazebo Harmonic 加入載具模型與感測器固定座。第一版可讓模型跟隨合成位姿，用於測量幾何和遮擋。需要可信的慣性量測時再用物理引擎驅動剛體。避免同一模型同時由位姿寫入與物理控制。
2. 固定座標樹為 `warehouse → demo_drone → lidar_link / imu_link / front_camera_link / down_camera_link`，相機另接 optical frame。世界採 ENU，機體前左上，光學座標右下前。記錄每個外參、相機內參和標記實際邊長。
3. 用 [ros_gz_bridge](https://github.com/gazebosim/ros_gz/tree/ros2/ros_gz_bridge) 依 [Harmonic 整合指南](https://gazebosim.org/docs/harmonic/ros2_integration/) 建立單向 Gazebo → ROS 2 橋接。逐項確認安裝版支援的型別、方向、QoS、frame_id 與時間戳。以下為建議的 ROS 端名稱。
4. 未來感測器模式採單一模擬時鐘。橋接 /clock 並讓感測、TF 和回放節點使用 use_sim_time。現有任務用主機單調時鐘，需另外實作暫停與時間重設同步。接收逾時保留獨立主機時鐘。
5. 將真值、觀測與估計分流。/sim/truth/* 只供評分，/sim/sensors/* 供感知，/sim/estimate/* 供任務。測試感測器模式時關閉規劃器讀取動態物件真值的捷徑。

## 模擬物件、開源方案與驗收

[Gazebo Sensors](https://gazebosim.org/libs/sensors/) 提供多種感測器模型。[Harmonic 感測器範例](https://gazebosim.org/docs/harmonic/sensors/) 可作為 SDF 與世界系統的起點。下表把資料產生器與後端演算法分開描述。

| 順序與物件 | 要實作的功能及 ROS 2 輸出 | 可採用的開源方案 | 第一個驗收案例 |
|---|---|---|---|
| 1　機體、真值與接觸 | 加入機體碰撞體、尺寸、感測器安裝點。發布 /sim/truth/odom 與碰撞事件 | Gazebo Sim [OdometryPublisher](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1OdometryPublisher.html) 設為三維，配合 Contact sensor | 已知位移 1 m、偏航 90°，確認軸向、比例與碰撞時間。真值停發時評分器應報缺資料 |
| 2　貨架、牆、紙箱、堆高機 | 補齊 visual、collision、材質、遮蔽與不同高度。另設不主動讓行的測試物件 | 沿用 [warehouse_gz.py](../../../../web_mission_dashboard/warehouse_gz.py) 與 Gazebo Sim SDF | 旋轉貨架、架空箱子、橫穿走道各跑一次。禁飛區只進規劃圖，不應出現在雷射上 |
| 3　水平 LiDAR | 水平掃描 10 Hz，設定視角、角解析度、盲區、量程、雜訊與漏掃。/sim/sensors/scan，LaserScan | Gazebo GPU LiDAR 單層掃描 | 正對距離感測器 2 m 的平牆，無雜訊中央量測誤差 ≤ 5 cm。加入紙箱後先看到近物，移除後恢復 |
| 4　三維 LiDAR | 多層垂直視角、點雲裁切、機身濾除。/sim/sensors/points，PointCloud2 | Gazebo GPU LiDAR，多層點雲可用 [pointcloud_to_laserscan](https://github.com/ros-perception/pointcloud_to_laserscan) 取高度切片 | 同一 XY 放高低兩個物件，點雲保留高度差。檢查切片不會把架空障礙誤判在地面 |
| 5　前視 RGB 相機 | 640×480、20 Hz、視角、內參、光照、遮擋與掉幀。/sim/sensors/front/image_raw 和 camera_info | Gazebo Camera，ROS Image 與 CameraInfo | 放置左右色塊，前進和偏航時檢查畫面方向、時間戳及內參。斷流時 UI 標為過期 |
| 6　前視 RGB-D | 深度影像、彩色配準、深度尺度、無效像素、點雲反投影。/sim/sensors/front/depth 和 points | Gazebo RGBD Camera 或 Depth Camera。後端可評估 [RTAB-Map ROS](https://github.com/introlab/rtabmap_ros) | 用 1、2、4 m 標靶檢查公尺尺度及深度邊界。無效深度保留未知狀態 |
| 7　下視相機與降落板 | 下視光學外參、標記 ID、邊長、角度、遮擋。/sim/sensors/down/image_rect、camera_info，輸出相對位姿與觀測時間 | Gazebo Camera 加帶紋理平面。[AprilTag](https://github.com/AprilRobotics/apriltag) 與 [apriltag_ros](https://github.com/christianrauch/apriltag_ros) | 偏移 20 cm 時核對方向。遮住、換錯 ID、延遲回覆均停止核准。獨立統計落點水平誤差，專案目標 < 30 cm |
| 8　IMU | 200 Hz 加速度及角速度、偏置、白雜訊、時差與遺失。/sim/sensors/imu，Imu | Gazebo IMU 與自製可重播的故障注入節點 | 靜止檢查重力方向與單位，轉 90° 比對角速度積分。模型瞬移資料不得用於 VIO 準確度評估 |
| 9　下視測距與氣壓計 | 量測離地距離、量程飽和、傾斜與氣壓漂移。/sim/sensors/range、pressure | Gazebo 窄視場 LiDAR 加 Range 轉接器、Air Pressure | 固定機體高度，在下方移入 0.5 m 箱子，測距應縮短，世界高度不變 |
| 10　電池與電源 | 容量、耗電、低電量、電壓與資料失效。/sim/sensors/battery，BatteryState | Gazebo [LinearBatteryPlugin](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1LinearBatteryPlugin.html)，另接任務策略 | 固定負載檢查電量遞減。測試低電量只觸發一次返航，斷流與零電量要能區分 |
| 11　定位來源與通訊 | 從影像、深度與 IMU 估計 /sim/estimate/odom。注入漂移、跳點、亂序、延遲與失聯 | RTAB-Map ROS 作 RGB-D 基準，擴充 [fault_injection.py](../../../../web_mission_dashboard/fault_injection.py) 與 rosbag2 | 真值與估計按時間配對，記錄軌跡誤差、失聯次數與恢復時間。不得以真值補缺 |

## 建議交付順序

- **走道避障**　先做 1–3。輸出一份 SDF、橋接 YAML、TF 設定和固定場景測試。記錄第一次觀測、規劃更新、停止或繞行時間。堆高機需另跑不讓行案例，排除現有讓行機制掩蓋碰撞。
- **視覺降落**　接著做 5、7、9。將標記姿態轉換到任務座標，再替換 [mission_nodes.py](../../../../web_mission_dashboard/mission_nodes.py) 的合成誤差來源。保留過期與單次核准檢查，另外驗證影像本身的新鮮度。
- **三維感知與定位**　按硬體選用 4 或 6，搭配 8、11。先錄影像、點雲、IMU、TF、真值與估計，再比較演算法。現有二維 A* 仍須另行擴充才能利用高度淨空。
- **任務韌性**　加入 10 與跨模組故障測試。每次保存世界版本、亂數種子、感測器參數、軟體版本、rosbag2、碰撞和任務事件。至少重跑正常、遮擋、中斷及恢復四組，分別報告成功率與延遲。

只驗證影像或點雲時可以先用固定感測器架。接入 PX4 SITL 後再切換機體來源，防止兩套程序同時發布同一份位姿或 TF。
