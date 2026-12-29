# D09　介面規格書

| 來源與使用端 | 名稱及 ROS 型別 | 契約 |
|---|---|---|
| 場景到視覺化 | /warehouse/static，visualization_msgs/MarkerArray | Reliable、Transient Local、深度 1，完整清單 |
| 場景到監看端 | /warehouse/forklift/pose，geometry_msgs/PoseStamped | 約 20 Hz，模型中心 |
| 任務到診斷 | /warehouse/odom，nav_msgs/Odometry | warehouse，姿態為 ENU，速度在機體座標 |
| 任務與降落 | /warehouse/landing/error、/warehouse/landing/approved，geometry_msgs/Vector3Stamped | 回覆須匹配內容及時間戳，許可只用一次 |
| 外部到唯讀橋接 | /odom，nav_msgs/Odometry | 範例 Profile 的 frame 為 odom，與倉儲 Topic 分開 |
| 規劃中的感測器 | /sim/sensors/scan，sensor_msgs/LaserScan | 10 Hz 為建議測試起點，尚待接線 |

[Profile](../../web_mission_dashboard/config/ros-enu.json)另含路徑、電池、壓縮影像等。詳見 [TF](tf-tree.md)、[QoS](qos.md) 及 [Web API](web-api.md)。

## 覆核要點

- [ ] 核對名稱、型別與發布訂閱端
- [ ] 確認軸向、原點、單位、QoS 和時鐘
- [ ] 驗證無效值、過期及重連行為

下一步建議由整合工程師執行。用實際端點補齊 QoS 和頻率。

參照 [WAREHOUSE.zh-TW.md](../05-modules/mission-manager/reference/WAREHOUSE.zh-TW.md) ／ [文件總索引](../README.md)
