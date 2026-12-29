# 資料流走讀

場景編輯經 POST /api/scene 送出。先查 revision，再準備幾何與套用更新，由 /ws 發回快照。倉儲模式另發布 Marker，Gazebo 模式再同步模型。外部來源經 topics.py 進入唯讀顯示，沒有反向飛控命令。

[API 契約](../06-interfaces/web-api.md)
