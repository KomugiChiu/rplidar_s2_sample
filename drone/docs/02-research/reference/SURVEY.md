# S09　Web Mission Dashboard 技術調研

本次調研以公開文件和專案原始碼說明為依據。表中的驗證項目是後續評估工作，尚未在本機部署五個外部專案。

| 優先度與來源 | 借鏡的設計 | 對本專案的決策 | 下一個比較實驗 |
|---|---|---|---|
| P0 [Aerostack2 通訊架構](https://aerostack2.github.io/_01_aerostack2_concepts/as2_communications/index.html) 與 [定位介面](https://aerostack2.github.io/_08_ros2_common_interfaces/state_estimator/index.html) | 在機體 namespace 下固定定位功能名稱，使用 PoseStamped 等通用訊息 | 以 position 等功能欄位隔離原生名稱。各機可使用不同前綴 | 同一頁輪流接兩個 namespace，確認切換時不混用航跡 |
| P0 [Vizanti](https://github.com/MoffKalast/vizanti) | 瀏覽器地圖、元件與 rosbridge | 保留現有 FastAPI，讓使用者在瀏覽器選擇來源 | 用 ROS 2 分支比較手機操作、離線啟動、QoS 適配 |
| P0 [Foxglove Topic API](https://docs.foxglove.dev/docs/extensions/extension-api/type-aliases/Topic) 與 [訊息轉換](https://docs.foxglove.dev/docs/extensions/extension-api/type-aliases/RegisterMessageConverterArgsTopic) | 分離 Topic 名稱、schema 和轉換器 | 只接受每個功能宣告支援的型別。欄位與座標轉換集中在 topics.py | 用同一段 bag 對照座標、頻率、時間戳與無效值 |
| P1 [DroneTrack Pi ROS](https://github.com/danielengineer92/dronetrack_pi_ros) | 應用層 /drone/ 命名與專用遙測訊息 | 先用通用訊息，任務事件等有額外語意時再評估自訂 msg | 評估任務狀態、事件 ID、錯誤碼能否完整重播 |
| P1 [ROSViz Web](https://github.com/prakash-aryan/rosviz-web) | 以 Topic 名稱發現多機及個別資料流 | 手動掃描並按型別篩選。避免自動切到另一台機體 | 多機器人測試同名尾碼、斷線、重連及帶寬 |

## 更換演算法的判定方式

1. 名稱不同但型別、座標、單位與語意一致時，修改設定檔即可，無須重發 /drone/ Topic。
2. 型別相同但 ENU、NED、相機光學座標或原點不同時，先轉換資料。僅修改 frame 名稱無法轉換座標。
3. 型別不同時，先看 topics.py 的 TYPES 和 convert。未支援的自訂訊息須新增轉接邏輯或上游轉換節點，並用已知樣本測試。
4. QoS、來源時間、估測有效性及重設計數器須分開驗證。接收頻率僅反映 Dashboard 收到的訊息。
5. 實際 SITL 驗收以相同時段的 QGC、ULog、ROS bag 對照，另測切換期間資料清除。後續再加入 TF2、來源時間和回放控制。

## 節點選型決策

VIO、建圖和規劃先核對資料契約，名稱不同優先使用方案原生 remap 或 Dashboard Profile。已用監控訂閱切換至隔離測試里程計驗證 remap。各候選方案仍須個別確認型別、座標、單位、時間及 QoS。若方案和使用端均無法處理共用轉換，再評估 [流程圖虛線框](../../05-modules/dashboard/figures/node-flow-v2.zh-TW.png) 的 `interface_adapter_node`，目前未建立。
