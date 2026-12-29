# D07　系統架構說明書

瀏覽器使用 REST 修改場景，WebSocket 接收任務。FastAPI 持有單一程序狀態。倉儲模式中，場景、任務、降落許可各有節點。外部遙測模式改由 dashboard_bridge_node 訂閱。Web 未接入飛控指令迴圈。

- [節點與實作表](reference/NODES.zh-TW.md)對應目前程式，先分辨實線、虛線與未建立的 Adapter。
- [資料流](data-flow.md)追蹤每筆操作。[座標](coordinate-frames.md)核對來源、單位與軸向。
- [硬體](hardware-architecture.md)及[軟體](software-architecture.md)分別記錄部署假設及程序責任。

![節點流程](../05-modules/dashboard/figures/node-flow-v2.zh-TW.png)

## 覆核要點

- [ ] 區分硬體、程序、節點及責任
- [ ] 走讀一條端到端資料流
- [ ] 標明未接線項目及失效影響

下一步建議由系統架構師執行。核對實際部署拓撲與目標圖。

參照 [ros2_px4_drone_architecture.html](reference/ros2_px4_drone_architecture.html) ／ [文件總索引](../README.md)
