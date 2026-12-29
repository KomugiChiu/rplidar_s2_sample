# 障礙物觀測

現有轉接只處理場景同步。未來由掃描資料建立觀測障礙，現有測試無法驗證感知。[外部模擬計畫](reference/EXTERNAL_SIMULATION.zh-TW.md)

| 審查位置 | 核對工作 |
|---|---|
| [實作入口](../../../web_mission_dashboard/warehouse_gz.py) | 對照目前輸入與異常分支 |
| [既有測試](../../../web_mission_dashboard/tests/warehouse_smoke.py) | 先在原版留下基準，分開記錄未涵蓋的案例 |
| [ADR-009](../../03-decisions/ADR-009.md) | 確認選項與取捨 |

## 替換與復原

先移除底圖內的測試物，再用空走道和遮擋對照，另驗 TC-OBS-00 至 04。保留原設定與舊版測試輸出。若結果不一致，移回原設定和原版程序，在相同輸入下重跑並附差異。記於[模組紀錄](../../templates/module-template.md)。
