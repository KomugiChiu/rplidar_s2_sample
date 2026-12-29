# D02　需求規格書

以下為交接用追溯編號。沿用原計畫的 S 編號，新增 REQ 用來拆分測試。正式驗收仍須按[驗證規格](../04-architecture/reference/ros2_px4_drone_vv_spec.html)逐條核對。

| 需求 | 情境與輸入 | 可觀察結果 | 驗證邊界 |
|---|---|---|---|
| REQ-WEB-001 / S01 | 兩分頁共同操作同一合成任務 | 一頁暫停後兩頁皆停止推進，續行後一致 | 本機單程序 |
| REQ-OBS-001 / S06 | 未預告箱體穿過掃描面 | 首次觀測後繞行或停止，無路時等待，移除後重驗路徑 | Gazebo 規劃中 |
| REQ-LAND-001 / S07 | 正常巡檢進入許可階段後中斷回覆 | 無有效回覆不得繼續下降 | 倉儲合成許可，不含手動早降 |
| REQ-MON-001 / S09 | 唯讀模式下送出任務請求 | 拒絕請求，無控制輸出 | 隔離 ROS 測試 |

修改任一門檻時保留舊版、變更原因、受影響的 ADR 及[重驗案例](../09-validation/acceptance-matrix.md)。

## 覆核要點

- [ ] 給每項需求唯一編號和場景
- [ ] 寫明輸入、限制、單位、成功條件
- [ ] 從需求查到正反測試與結果

下一步建議由需求負責人執行。補齊 S01 至 S09 與驗收案例的對照。

參照 [requirements-review.html](../04-architecture/reference/research-review/requirements-review.html) ／ [文件總索引](../README.md)
