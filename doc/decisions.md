# #43 模型與場景轉換決議索引

編號沿用 [#43 設計稿第 8 節](https://github.com/ycpss91255-lab/asset_converter/issues/43)。留言按功能盤點進度。表中標為「提案」的內容，盤點留言尚未記錄逐項裁決。

| 編號 | 議題 | 實作或提案狀態 | #43 進度留言 |
| --- | --- | --- | --- |
| [D1] | USD 幾何來源 | 官方轉換器讀取展開後的 URDF，Isaac 後端套用基座規則與物理屬性。 | [USD 後處理][model] |
| [D2] | CLI 入口 | Docker 中可用 `python -m asset_converter model`，場景使用同一入口的 `scene` 子命令。 | [模型 CLI][model]、[場景 CLI][scene] |
| [D3] | TOML 版本 | 致動器與感測器採 `schema_version = "1.0"`，場景採整數 `schema = 1`。 | [模型前端][model]、[場景前端][scene] |
| [D4] | xacro 展開與套件路徑 | 使用 Python xacro，以套件對照表解析引用，在預檢前展開到暫存目錄。 | [xacro 與 #220][scene] |
| [D5] | 場景格式 | 共用 Scene IR，由 Isaac 寫入 `scene.usda` 並以相對路徑引用模型。 | [三個場景輸出器][scene] |
| [D6] | 關節增益與預設值 | Drive 以 SI 儲存增益。位置模式使用 kp、kd，速度模式使用 kv。省略致動器 TOML 時 Isaac 沿用 URDF 衍生值。 | [Drive IR 與 USD][model] |
| [D7] | 感測器來源 | 共用 Sensor IR 取自感測器 TOML，掛載連桿及其座標系取自 URDF。 | [感測器前端][model] |
| [D8] | 光達與連續關節 | Isaac 寫入 `OmniLidar`。連續關節可多圈旋轉，角位置上下限無有限值。 | [模型後端盤點][model] |
| [D9] | 場景物件與重力 | 場景第 1 版用 `[[objects]]` 列出各實例，`[physics].gravity` 為共用欄位。`motion_type`、`count` 和 `spacing` 屬原設計提案。 | [場景 TOML 與 #232][scene] |
| [D10] | 後端模組位置 | USD 模型與場景實作位於 `backends/isaac/`，舊入口保留轉接層，三個後端共用登錄表。 | [後端遷移與 #243][backends] |
| [D11] | 轉換損失與清單 | 後端透過 LossReport 記錄近似及不支援的欄位。MuJoCo 另寫 `conversion_report.json`。輸入雜湊與版本清單屬原設計提案。 | [損失報告與 #168、#183、#185][model] |
| [D12] | URDF 與 TOML 的衝突 | 提案要求同欄位出現矛盾時，錯誤訊息列出兩個來源。 | [TOML 前端盤點][model] |
| [D13] | 跨儲存庫驗證 | 設計稿將 S5、S6、R5、R8 的執行階段驗證交由 Isaac 端，本庫負責轉換產物的靜態檢查。此分工仍屬提案。 | [驗收進度盤點][backends] |
| [D14] | Schema 歸屬及驗證工具 | 各 TOML 前端在本庫檢查版本與欄位。共用 JSON Schema 的長期維護歸屬仍屬提案。 | [模型前端][model]、[場景前端][scene] |

[model]: https://github.com/ycpss91255-lab/asset_converter/issues/43#issuecomment-7531745775
[scene]: https://github.com/ycpss91255-lab/asset_converter/issues/43#issuecomment-7539632082
[backends]: https://github.com/ycpss91255-lab/asset_converter/issues/43#issuecomment-7542506031
