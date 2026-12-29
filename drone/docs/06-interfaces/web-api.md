# Web API 與版本處理

GET /api/analysis 取得程序、來源與可用錄製資料。POST /api/preview、/api/scene 檢查同源及 revision。舊版回 409 時先重讀。唯讀模式的任務操作回 403。POST /api/topics 限同源唯讀設定，錄製中拒絕切換。/ws?delta=1&managed=1 先送完整快照，後續 null 表示清除。

[路由與資料模型](../../web_mission_dashboard/server.py)
