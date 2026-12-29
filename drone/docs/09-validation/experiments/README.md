# D06　實驗與評估報告

### EXP-WEB-001　顯示模式對照

2026-12-27，i5-1335U、Linux、無頭 Chromium 1440 × 960。合成任務啟動 1.1 秒後量測 6 秒，三輪取中位數。標準 15 FPS、10 Hz，省電 5 FPS、2 Hz。兩組皆錄回放。

| 量測 | 標準 | 省電 | 相對降幅 |
|---|---:|---:|---:|
| Chromium CPU，單一核心為 100% | 30.81% | 4.66% | 84.9% |
| 主 WebSocket 本文，bytes | 32,198 | 8,013 | 75.1% |

降幅用兩組差值除以標準值。內插、航跡與頻率一起改動，不能分離各自效果。重跑時使用來源報告「重跑方式」的腳本，保存每輪數值和異常，再比中位數。若要判斷單一參數，其他條件維持不變。未測 ARM 或整機耗電。

另見[節點測試](../benchmarks/reference/NODE_PERFORMANCE.zh-TW.md)與[實驗範本](../../templates/experiment-template.md)。

## 覆核要點

- [ ] 固定版本、環境、輸入及對照組
- [ ] 保留指令、次數、原始值與單位
- [ ] 重算結果並敘明不可外推的範圍

下一步建議由測試工程師執行。由另一人重跑標準及省電模式。

參照 [PERFORMANCE.zh-TW.md](../benchmarks/reference/PERFORMANCE.zh-TW.md) ／ [文件總索引](../../README.md)
