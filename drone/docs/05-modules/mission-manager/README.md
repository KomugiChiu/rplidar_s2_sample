# 任務管理

合成任務推進巡檢、返航與下降階段。無有效許可時維持高度。[倉庫啟動與故障測試](reference/WAREHOUSE.zh-TW.md)

| 審查位置 | 核對工作 |
|---|---|
| [實作入口](../../../web_mission_dashboard/mission_nodes.py) | 對照目前輸入與異常分支 |
| [既有測試](../../../web_mission_dashboard/tests/architecture.sh) | 先在原版留下基準，分開記錄未涵蓋的案例 |
| [ADR-017](../../03-decisions/ADR-017.md) | 確認選項與取捨 |

## 替換與復原

重演正常回覆、缺少回覆、舊回覆及恢復。使用專用 domain。保留原設定與舊版測試輸出。若結果不一致，移回原設定和原版程序，在相同輸入下重跑並附差異。記於[模組紀錄](../../templates/module-template.md)。
