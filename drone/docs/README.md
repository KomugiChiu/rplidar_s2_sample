# 無人機專案知識交接

**2026-12-29 交接版**　以 e93b4fa 及當日工作區為基準。新寫的文件是供工程團隊確認的初稿。專案當前狀態請查 Git 根目錄的 PROGRESS.md。

[知識傳承一頁指南](handover.zh-TW.html) ／ [Excel 查核表](../outputs/handover-20261229/Drone_Knowledge_Audit.xlsx) ／ [文件與流程手冊](handbook.md) ／ [既有文件及媒體](inventory.md)

| 想完成的工作 | 建議順序 |
|---|---|
| 第一次接手 | [看導覽](11-onboarding/media/web-tour/flightdeck.zh-TW.html)、[啟動展示](07-development/environment-setup.md)、[獨立演練](11-onboarding/handover-checklist.md) |
| 判斷為何選某方案 | [調研](02-research/README.md)、[18 項決策](03-decisions/README.md)、[效能實驗](09-validation/experiments/README.md) |
| 繼續走道避障 | [下一輪計畫](01-overview/reference/PLAN.md)、[感測器取捨](03-decisions/ADR-009.md)、[驗收矩陣](09-validation/acceptance-matrix.md) |
| 追查故障 | [介面](06-interfaces/ros-topics.md)、[排錯](08-operations/troubleshooting.md)、[已知問題](10-knowledge/known-issues.md) |

## 核心文件

| 編號 | 文件入口 | 優先度 | 建議分工 | 本輪待辦 |
|---|---|---|---|---|
| D01 | [專案總覽](01-overview/project-overview.md) | P0 | 技術負責人 | 標出本次交接涵蓋的版本與接手人 |
| D02 | [需求規格書](01-overview/requirements.md) | P0 | 需求負責人 | 補齊 S01 至 S09 與驗收案例的對照 |
| D03 | [技術發展路線圖](01-overview/roadmap.md) | P1 | 專案負責人 | 逐階段確認交付窗口及負責人 |
| D04 | [技術調研報告](02-research/README.md) | P0 | 方案評估人 | 補同一資料集的候選方案驗證 |
| D05 | [技術選型與決策紀錄](03-decisions/README.md) | P0 | 架構負責人 | 先確認 ADR-001 與 ADR-009 的適用範圍 |
| D06 | [實驗與評估報告](09-validation/experiments/README.md) | P0 | 測試工程師 | 由另一人重跑標準及省電模式 |
| D07 | [系統架構說明書](04-architecture/system-architecture.md) | P0 | 系統架構師 | 核對實際部署拓撲與目標圖 |
| D08 | [模組詳細設計書](05-modules/README.md) | P0 | 模組維護人 | 補齊待選型模組的介面與替換測試 |
| D09 | [介面規格書](06-interfaces/ros-topics.md) | P0 | 整合工程師 | 用實際端點補齊 QoS 和頻率 |
| D10 | [參數與調校指南](06-interfaces/tuning.md) | P0 | 演算法工程師 | 補充各機型的可接受區間及數據 |
| D11 | [環境建置指南](07-development/environment-setup.md) | P0 | 開發環境維護人 | 在第二台主機重建及保存套件版本 |
| D12 | [開發者指南](07-development/developer-guide.md) | P1 | 開發工程師 | 請新人演練新增來源及還原 |
| D13 | [系統操作手冊](08-operations/operation-manual.md) | P0 | 操作負責人 | 在乾淨設定下由接手者完成展示 |
| D14 | [故障排除手冊](08-operations/troubleshooting.md) | P0 | 維運工程師 | 在隔離環境重演三項異常 |
| D15 | [測試與驗收規格書](09-validation/test-plan.md) | P0 | 驗收負責人 | 完成感測器階段前兩項測試後附證據 |
| D16 | [問題與經驗紀錄](10-knowledge/lessons-learned.md) | P0 | 問題處理人 | 補上效能原始採樣及歷史問題連結 |
| D17 | [風險與技術債清單](10-knowledge/technical-debt.md) | P1 | 技術負責人 | 指派責任人並約定下次複查時間 |
| D18 | [新人接手指南](11-onboarding/getting-started.md) | P0 | 帶教人與接手人 | 安排獨立演練並重測需要提示的項目 |

## 可複製的紀錄表

[技術選型與決策](templates/decision-template.md) ／ [模組設計與替換](templates/module-template.md) ／ [實驗報告](templates/experiment-template.md) ／ [問題與經驗](templates/issue-template.md) ／ [參數調校](templates/tuning-template.md) ／ [接手演練](templates/handover-template.md)

## 版本與連結

請保留 drone/ 內部結構。依照 [清冊](inventory.md) 核對原件與副本，執行 `python3 docs/verify.py`。使用專案原碼啟動程式，reference 內的檔案只供閱讀。

## 維護離線手冊

在 drone/ 執行 `python3 docs/render.py`，再執行 `python3 docs/verify.py`。重建使用 Python 的 Markdown 與 beautifulsoup4 套件。瀏覽及連結檢查不需安裝這兩個套件。更新後請保留完整目錄供相對連結使用。
