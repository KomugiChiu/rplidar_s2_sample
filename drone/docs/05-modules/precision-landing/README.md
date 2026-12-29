# 降落許可

正常倉儲降落檢查 warehouse、水平方向誤差不超過 0.10 m、高度有限且為正。回覆內容與時間須匹配，0.25 秒內僅使用一次。

| 審查位置 | 核對工作 |
|---|---|
| [實作入口](../../../web_mission_dashboard/mission_nodes.py) | 對照目前輸入與異常分支 |
| [既有測試](../../../web_mission_dashboard/tests/architecture.py) | 先在原版留下基準，分開記錄未涵蓋的案例 |
| [ADR-012](../../03-decisions/ADR-012.md) | 確認選項與取捨 |

## 替換與復原

用相同誤差序列測重複及遲到的回覆。AprilTag 的視覺誤差須另驗。保留原設定與舊版測試輸出。若結果不一致，移回原設定和原版程序，在相同輸入下重跑並附差異。記於[模組紀錄](../../templates/module-template.md)。
