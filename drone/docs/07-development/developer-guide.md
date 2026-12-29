# D12　開發者指南

從 [server.py](../../web_mission_dashboard/server.py) 找入口。場景與路徑看 mission.py、clearance.py，訂閱看 topics.py，畫面看 static/app.js。先執行[環境基準](environment-setup.md)。

**練習 H05**　在 web_mission_dashboard/ 執行下列指令。只改暫存副本，檢查 diff 中 position 名稱，結束時回到原 Profile。

```bash
trial="$(mktemp -d)"
cp config/ros-enu.json "$trial/profile.json"
sed -i 's|"/odom"|"/training/odom"|' "$trial/profile.json"
.venv/bin/python -m json.tool "$trial/profile.json" >/dev/null
diff -u config/ros-enu.json "$trial/profile.json"
.venv/bin/python -B -m unittest discover -s tests -v
```

diff 在有差異時回傳 1 屬預期。此練習只確認設定差異。真實接入還需驗證命名空間、frame 與 QoS。提交前比對 git diff，更新 D09、ADR-001 和使用到的測試紀錄。

## 覆核要點

- [ ] 指出入口和相關測試檔案
- [ ] 完成一項可回復的小變更
- [ ] 驗證回歸、還原與文件更新

下一步建議由開發工程師執行。請新人演練新增來源及還原。

參照 [NODES.zh-TW.md](../04-architecture/reference/NODES.zh-TW.md) ／ [文件總索引](../README.md)
