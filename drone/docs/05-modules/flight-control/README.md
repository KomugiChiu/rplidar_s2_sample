# 飛控介面

MockFlight 提供 ENU 位姿、速度、航向與角速度，缺少質量、推力及風場回授。[教學](reference/px4_ros2_offboard.zh-TW.html)和[動畫](reference/px4_ros2_offboard_motion.zh-TW.html)為獨立說明。

| 審查位置 | 核對工作 |
|---|---|
| [實作入口](../../../web_mission_dashboard/flight.py) | 對照目前輸入與異常分支 |
| [既有測試](../../../web_mission_dashboard/tests/test_flight.py) | 先在原版留下基準，分開記錄未涵蓋的案例 |
| [ADR-016](../../03-decisions/ADR-016.md) | 確認選項與取捨 |

## 替換與復原

替換前以相同輸入測試 hold、轉向與中斷。PX4 SITL 另行設計驗收。保留原設定與舊版測試輸出。若結果不一致，移回原設定和原版程序，在相同輸入下重跑並附差異。記於[模組紀錄](../../templates/module-template.md)。
