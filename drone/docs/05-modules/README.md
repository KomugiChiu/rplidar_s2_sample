# D08　模組詳細設計書

依下列入口走讀程式。每次修改要指出輸入、輸出、狀態轉移、逾時、相依端及失敗時的預期行為。提案中的模組先定義可重跑的契約測試。

[儀表板](dashboard/README.md) ／ [任務](mission-manager/README.md) ／ [定位](localization/README.md) ／ [規劃](planning/README.md) ／ [避障](obstacle-avoidance/README.md) ／ [降落](precision-landing/README.md) ／ [飛控](flight-control/README.md)

更換模組前保存 Profile、舊版 commit 與同一輸入樣本。在隔離環境比較輸出型別、時間、軸向及失效行為。無法維持契約時，先還原設定與舊版，重跑基準，再評估轉接。使用[替換紀錄](../templates/module-template.md)。

## 覆核要點

- [ ] 記錄輸入、內部狀態與輸出
- [ ] 定位實作、異常分支及相依模組
- [ ] 示範替換、回復與回歸測試

下一步建議由模組維護人執行。補齊待選型模組的介面與替換測試。

參照 [NODES.zh-TW.md](../04-architecture/reference/NODES.zh-TW.md) ／ [文件總索引](../README.md)
