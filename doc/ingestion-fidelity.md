# 從 URDF 轉換模型時的保真度

從 SolidWorks 匯出 URDF 後，應核對目標格式能否表達原模型的材質、碰撞形狀與物理參數。下表依 main 的程式與測試評估 [ADR-0020] 的七項原則及後續更新。跨格式驗證採用官方格式與解析器：USD 以 pxr 讀取材質、UsdGeom 幾何與 UsdPhysics 屬性，SDF 以 `gz sdf -k` 檢查，MJCF 以 `mujoco.MjModel.from_xml_path` 載入。三個目標的比較來自 [#121 的 CPU 實驗與決議]。

| ADR 項目 | 判定 | 現況與依據 | 後續議題 |
| --- | --- | --- | --- |
| 1. 視覺網格與材質 | 仍適用 | 要保留外觀顏色，請保留 DAE 及其材質。USD 綁定的材質會保留漫反射色；STL 沒有顏色。MuJoCo 會拒絕 DAE，須另備 OBJ 或 STL。[DAE 顏色測試](../test/pytest/unit/test_dae_color.py#L85)、[MuJoCo 格式檢查](../test/pytest/unit/test_preflight.py#L67) | [#74] 代表性機器人的顏色驗收 |
| 2. 凹形碰撞 | 原則仍適用，舊設定已被取代 | 用凸包會填平凹槽。要保留開口，可在 `contact.toml` 為該碰撞網格指定 `approximation = "convex_decomposition"`，USD 會寫入 `MeshCollisionAPI`。實驗中的凹槽省略設定後變成 `convexHull`，沒有損失回報，連 `--strict` 也成功。[USD 寫入位置](../asset_converter/collision_usd.py#L81)、[凹槽驗證](../test/pytest/e2e/test_reference_robot.py#L14) | [#244] 對未設定近似的非凸網格回報損失，嚴格模式下失敗。[#74]、[#38] 追蹤端到端驗收，[#242] 比對各目標的近似方式。 |
| 3. 關節驅動 | 原則仍適用，舊設定已被取代 | 用 `actuation.toml` 指定模式與增益，取代 Isaac Lab 的 `JointDriveCfg` 與 `run_multi_physics_conversion`。寫入 USD `DriveAPI` 時，旋轉關節的每弧度增益乘以 π/180，直線關節沿用每公尺增益。[速度模式測試](../test/pytest/unit/test_drive.py#L301)、[位置模式測試](../test/pytest/unit/test_drive.py#L316) | [#74] 驗收驅動模式與增益 |
| 4. 固定關節與感測器掛點 | 已被取代 | 舊版 `merge_fixed_joints` 的掛點規則已退役。Isaac 輸出會將無質量的固定座標框保留為 `Xform`，感測器可直接掛在該框上；帶慣量的固定連桿保留固定關節。在同一個缺少慣量的掛點探針上，Gazebo 與 MuJoCo 都拒絕轉換。[座標框測試](../test/pytest/unit/test_obj_sensor_frames.py#L142)、[固定關節測試](../test/pytest/unit/test_obj_sensor_frames.py#L173) | [#242] 比對各目標如何處理無質量連桿 |
| 5. 質量與慣量 | 仍適用，已加強檢查 | 質量與慣量張量由 CAD 提供。Isaac 在轉換前拒絕有碰撞幾何卻缺少正質量的連桿；建置時也會驗證輸出的剛體質量與碰撞用途。[轉換前檢查](../asset_converter/preflight.py#L133)、[無質量碰撞的反例](../test/pytest/simready/test_robot_body.py#L114) | — |
| 6. xacro、套件路徑與單位 | 部分完成 | CLI 會展開 xacro，並依 `--package` 對應解析 `package://`；找不到套件即回報錯誤。目前仍須自行確認尺寸以公尺表示、網格縮放正確。[端到端測試 `test_reference_robot_xacro_to_usd`](../test/pytest/e2e/test_reference_robot.py#L14)、[未知套件測試](../test/pytest/unit/test_preflight.py#L83) | [#245] 在轉換前檢查單位與網格縮放，異常時拒絕轉換。[#38] 追蹤端到端驗收。 |
| 7. SolidWorks 匯出的關節類型 | 仍適用（匯出政策） | ADR 所用的匯出器產生 `fixed`、`revolute`、`prismatic` 或 `continuous`。這條匯出流程無須為 `floating`、`planar` 加入特殊處理；一般 URDF 的中介模型仍列有這兩型。[代表模型的旋轉關節](../test/pytest/fixtures/tilt_tray/tilt_tray.urdf.xacro#L33)、[中介模型的關節類型](../asset_converter/ir/model.py#L16) | — |
| 更新：單一 USD、schema 載入與 importer 版本 | 已被取代 | 現行流程使用官方 urdf-usd-converter 0.4.0，搬移根檔 `*.usda` 時須一併保留同層 `Payload/`。舊流程的 `Stage.Export` 單檔輸出、`newton_usd_schemas` 路徑修補及 importer 2.4.31／3.11.2 的版本條件僅保留在原 ADR。[套件版本](../requirements.txt#L4)、[輸出圖層驗證](../test/pytest/e2e/test_reference_robot.py#L29) | [#74] 驗收轉出的 USD，載入 Isaac 並執行的驗收由 isaac 專案負責。 |

[ADR-0020]: https://github.com/ycpss91255-lab/isaac/blob/cc745b51220b9447c8ffa099a5fb9792cb9ff16e/src/doc/adr/0020-urdf-usd-ingestion-fidelity.md
[#121 的 CPU 實驗與決議]: https://github.com/ycpss91255-lab/asset_converter/issues/121#issuecomment-7539775193
[#244]: https://github.com/ycpss91255-lab/asset_converter/issues/244
[#245]: https://github.com/ycpss91255-lab/asset_converter/issues/245
[#74]: https://github.com/ycpss91255-lab/asset_converter/issues/74
[#38]: https://github.com/ycpss91255-lab/asset_converter/issues/38
[#242]: https://github.com/ycpss91255-lab/asset_converter/issues/242
