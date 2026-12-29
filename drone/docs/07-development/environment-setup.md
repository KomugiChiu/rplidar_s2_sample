# D11　環境建置指南

在 drone/ 開啟終端。純 Web 使用 Python 3.12、venv 與首次下載依賴的網路。套件版本區間以 [requirements.txt](../../web_mission_dashboard/requirements.txt) 為準。新環境先確認所選連接埠空閒。

```bash
cd web_mission_dashboard
python3 --version
export XDG_STATE_HOME="$(mktemp -d)"
./start.sh --port 8090
```

[啟動腳本](../../web_mission_dashboard/start.sh)建立 .venv，依相依檔安裝並使用獨立狀態目錄。連到 http://127.0.0.1:8090/ 確認首頁，按 Ctrl+C 後執行下列命令。保留暫存路徑供查核，結束後關閉該終端以解除環境變數。

```bash
.venv/bin/python -m pip freeze
.venv/bin/python -B -m unittest discover -s tests -v
```

需要 ROS 2 Jazzy 或 Harmonic 時另依[倉儲程序](../05-modules/mission-manager/reference/WAREHOUSE.zh-TW.md)準備本機隔離 domain 和專用 world。瀏覽器測試另需 Node.js、Playwright 與 Chromium。既有工作區成功不能代表乾淨主機已通過。

## 覆核要點

- [ ] 列出必要及選配依賴版本
- [ ] 在乾淨環境建置並記錄指令
- [ ] 通過最小啟動測試並能清理

下一步建議由開發環境維護人執行。在第二台主機重建及保存套件版本。

參照 [README.md](../08-operations/reference/README.md) ／ [文件總索引](../README.md)
