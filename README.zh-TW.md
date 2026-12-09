# asset_converter

URDF + TOML 轉 USD 轉換工具。在官方 urdf-usd-converter 基礎上補充：TOML 驅動的 DriveAPI、感測器 prim 建立、world link 處理（fixed vs floating）、碰撞網格近似設定。

## 目前狀態

早期階段。包含設計規劃（issue #1）及從 isaac repo 擷取的感測器種子程式碼。

## 感測器種子程式碼

從 ycpss91255-lab/isaac @ c068e3a 擷取。感測器建立程式碼（Camera / LiDAR / IMU USD prims）將在後續重構為乾淨的 API。

詳見 [SOURCE.md](SOURCE.md) 了解種子檔案的來源與 layer 切分。

種子程式碼的驗證邏輯由 `devel-test` 內的 pytest 涵蓋（`test/pytest/unit/test_sensor_validation.py`），`seed/` 出現語法錯誤會讓建置失敗。需要 Isaac Sim 的部分（`setup_sensor` 等）是參考程式碼，不在功能測試範圍內。

## 用法

將 URDF 或 xacro 模型轉成分層 USD。

```bash
just docker run -- python -m asset_converter model robot.urdf.xacro --target isaac -o OUT \
    [--package NAME=PATH]... \
    [--xacro-arg name:=value]... \
    [--actuation config/actuation.toml] \
    [--sensors config/sensors.toml [--sensor-root DIR]] \
    [--contact config/contact.toml] \
    [--variants config/variants.toml]
```

- `--target` 指定後端，為必填參數。`isaac` 寫出 USD。`gazebo` 以 `gz sdf -p` 轉換 URDF，通過 `gz sdf -k` 驗證後，在 `OUT/<模型名稱>/` 寫入 `model.sdf`、`model.config` 並建立 `meshes/` 目錄。Mesh URI 沿用解析器輸出的值。
- Gazebo 需要在 `PATH` 中找到 `gz`。模型沿用解析器輸出的 SDF 版本（Harmonic 為 1.11，Ionic 為 1.12）。Ionic 另需安裝 `sdformat15-cli`。每個 URDF link 都需要 `<inertial>` 元素。
- `just docker run -- python -m asset_converter model robot.urdf --target mujoco -o OUT` 會產生 `OUT/robot.xml`，並複製模型引用的網格檔。
- Isaac、Gazebo 和 MuJoCo 都支援 `.urdf`、`.urdf.xacro` 和 `.xacro`。轉換映像會以官方 Python 套件將 xacro 展開為暫存 URDF，再執行預檢。純 URDF 直接進入預檢。
- `--package NAME=PATH` 將 `$(find NAME)` 與 `package://NAME/` 對應到同一個套件目錄。套件根目錄和網格的相對路徑以入口模型所在目錄為準。每個套件各指定一次。
- 每個要覆寫的參數各用一次 `--xacro-arg name:=value`，例如 `--xacro-arg position:=rear --xacro-arg device:=lidar`。省略的參數會沿用 xacro 宣告的預設值。
- TOML 檔皆為選填，不會自動搜尋。
- Exit code：`0` 成功；`1` 轉換或驗證失敗（訊息指出檔案或欄位，不印 traceback，不留輸出）；`2` 用法錯誤。

### 感測器模型參照

在 schema 1.1 中，每個 `[[sensor]]` 指定感測器名稱、xacro 展開後的 URDF link，以及相對於 `--sensor-root DIR` 的模型路徑。D455 測試案例以 `--xacro-arg name:=front_cam` 展開後使用下列設定。

```toml
schema_version = "1.1"

[[sensor]]
name = "front_cam"
link = "front_cam_link"
model = "sensor/realsense/d455"
```

轉換器從 `DIR/sensor/realsense/d455/config/sensor.toml` 讀取規格。模型檔的頂層沿用 schema 1.0 的 `type`、`update_rate_hz`、各類型專屬欄位與選填的 `[extras]`。schema 1.0 仍支援直接在機器人的感測器條目填寫規格。模型檔格式目前以本 repo 的測試 fixture 為準，待 sim_asset#100 確認。

### 模型單位檢查

所有後端都會預檢視覺與碰撞網格。套用 URDF 的 mesh scale 後，若包圍盒任一軸長度超過 50 m，或三軸長度皆小於 1 mm，預檢會報錯。以毫米匯出的 STL 可設定 `scale="0.001 0.001 0.001"`，將座標換算為公尺。

連桿質量超過 10000 kg 時也會報錯。若連桿上每個碰撞體的包圍盒體積都可量測且大於零，預檢會將連桿質量除以這些體積的總和。比值超過 1,000,000 kg/m³ 時，請檢查質量與長度單位。

確認模型尺寸與質量正確後，可在 `model` 加上 `--skip-unit-check` 略過單位檢查。其餘預檢照常執行。三個後端都會在 stderr 提示已略過檢查，並將 `"skipped_checks": ["unit"]` 寫入 `OUT/conversion_report.json`。

### 碰撞網格近似方式

在 `--contact config/contact.toml` 中，`approximation` 可設為 `convex_hull`（預設）、`convex_decomposition` 或 `none`。具名 URDF 碰撞體的設定優先於連桿設定，其次才採用模型預設值。下例讓托盤使用凸分解，只有邊緣使用凸包。

```toml
schema_version = "1.0"

[collision.default]
approximation = "convex_hull"

[collision.link.tray]
approximation = "convex_decomposition"

[collision.link.tray.collision.rim]
approximation = "convex_hull"
```

Isaac 會將 `convexHull`、`convexDecomposition` 或 `none` 寫入 `Payload/Physics.usda` 的 `physics:approximation`。原始三角網格（`none`）僅適用於靜態或運動學剛體。對基本形狀指定此欄位時會發出警告並略過。

MuJoCo 對每個網格取凸包。若要保留凹槽，請在同一個 URDF 連桿上提供多個預先分解的凸碰撞體。對單一網格指定另外兩種設定會回報轉換遺失並終止。Gazebo 由物理引擎處理碰撞網格。要求凸包而預設 DART 保留凹面時，會在遺失報告中記錄差異；另外兩種設定則記為由引擎決定。

### 顏色變體

使用 `--target isaac` 轉換時，加上 `--variants config/variants.toml` 可在模型的 `defaultPrim` 建立 USD `color` 變體集。此選項僅支援 Isaac。開啟模型時預設選取 `wood`，切換變體即可更換 `bindings` 所列連桿的視覺材質。

TOML 格式為暫定，正式格式以 sim_asset 的決定為準。下例假設 URDF 定義了 `deck` 連桿與 `enamel` 材質。每筆綁定可指定 URDF 材質名稱，或使用 `diffuse_rgb` 指定三個介於 0 到 1（含）之間的分量。

```toml
schema_version = "1.0"

[[variant_set]]
name = "color"
default = "wood"

[[variant_set.variant]]
name = "wood"
bindings = [{ link = "deck", material = { diffuse_rgb = [0.5, 0.25, 0.125] } }]

[[variant_set.variant]]
name = "white"
bindings = [{ link = "deck", material = "enamel" }]
```

## 在 sim_asset CI 中驗證模型

在轉換器容器內執行下列指令。輸入可以是 URDF 或 xacro，套件路徑與 TOML 檔案應與轉換時一致。有感測器設定時，加上 `--sensors config/sensors.toml`。

```bash
python -m asset_converter validate test/pytest/fixtures/tilt_tray/portable.urdf.xacro \
    --target all --package test_meshes=.. \
    --actuation test/pytest/fixtures/tilt_tray/actuation.toml \
    --contact test/pytest/fixtures/tilt_tray/contact.toml > validation.json
```

若 schema 1.1 的感測器設定參照模型，請用 `--sensor-root DIR` 指定轉換時使用的根目錄。`validate` 會依各筆 `model` 的值讀取 `DIR/<model>/config/sensor.toml`。

```bash
python -m asset_converter validate robot.urdf --target gazebo \
    --sensors config/sensors.toml --sensor-root sensor_models > validation.json
```

預設目標為 `all`，也可指定 `isaac`、`gazebo` 或 `mujoco`。指令在暫存目錄轉換並讀回模型，比對連桿數、關節數、關節型別，以及各連桿的質量與主慣性矩（相對容許誤差 `1e-6`）。Gazebo 合併固定關節時，使用合併後的總質量與相對於共同質心的慣量進行比對。

將 `validation.json` 保存為 CI 建置產物。標準錯誤輸出會列出各目標的結果。結束碼 `0` 表示全部通過，`1` 表示轉換、讀回或比對失敗，`2` 表示指令參數有誤。

## 從 SolidWorks 將自己的機器人轉成 USD

1. 從 SolidWorks 將組合件匯出成 URDF 套件。有色外觀請保留含漫反射材質的 DAE 網格。開口必須保留的零件另行匯出碰撞網格。
2. 整理 URDF 或 xacro 時，確認尺寸使用公尺、質量使用公斤、慣量使用 kg·m²，並核對各關節的轉軸與行程限制。網格路徑應指向套件內的檔案，例如 `package://my_robot/meshes/tray.dae`。
3. 在 `actuation.toml` 填入受驅動關節的 URDF 名稱、`mode = "position"`、`kp_Nm_rad` 與 `kd_Nms_rad`。在 `contact.toml` 將具名凹形碰撞網格的 `approximation` 設為 `"convex_decomposition"`。

在轉換容器內切換到本儲存庫的根目錄，即可執行傾斜托盤範例。

```bash
python -m asset_converter model test/pytest/fixtures/tilt_tray/tilt_tray.urdf.xacro \
    --target isaac --package test_meshes=.. \
    --actuation test/pytest/fixtures/tilt_tray/actuation.toml \
    --contact test/pytest/fixtures/tilt_tray/contact.toml -o out/tilt_tray
```

換成自己的機器人時，請替換模型與 TOML 路徑，並將 `test_meshes=..` 改成網格 URI 中的套件名及其相對於模型的目錄。指令會展開 xacro、檢查網格路徑與質量，並印出根 USD 路徑。範例的根檔是 `out/tilt_tray/tilt_tray.usda`，搬移時須一併保留同層的 `Payload/` 目錄。
各目標格式能保留哪些模型資訊，請見 [URDF 轉換保真度評估](doc/ingestion-fidelity.md)。

## 場景配置（`scene.toml`）

用 `--target` 選擇 `isaac`、`gazebo` 或 `mujoco`。指令會驗證場景與模型檔案。場景中的物件與光源名稱必須互不重複。

- 使用 Gazebo 時，每個 `model` 欄位指向模型檔案，例如 `robots/arm/model.sdf`。libsdformat 驗證 world 與引用的模型後，指令會輸出 `OUT/scene.sdf`。
- MuJoCo 會輸出 `OUT/scene.xml`，並將轉換損失記錄在 `OUT/conversion_report.json`。
- Isaac 的場景輸出尚未實作，指令會在驗證後回傳結束碼 1（#228）。

```bash
just docker run -- python -m asset_converter scene scene.toml --target gazebo -o OUT --package sim_asset=/assets
```

模型路徑相對於 `sim_asset` 掛載根目錄（此例為 `/assets`），預設為目前工作目錄。`package://NAME/path` 依對應的 `--package NAME=PATH` 解析。若套件根目錄使用相對路徑，則以 TOML 檔所在目錄為基準。

```toml
schema = 1

[robot]
model = "robots/arm/model.sdf"

[[objects]]
name = "crate"
model = "props/crate/model.sdf"
pose = { xyz = [1, 0, 0.5], rpy = [0, 0, 1.57] }

[physics]
gravity = [0, 0, -9.81]
step_s = 0.002

[environment]
ground = true

[[light]]
name = "lamp"
type = "spot"
pose = { xyz = [0, 0, 3], rpy = [0, 0, 0] }
color_rgb = [1, 0.9, 0.8]
cast_shadows = true
outer_angle_rad = 1.0
```

版本 1 要求整數 `schema = 1` 與一個指定模型檔案的 `[robot]`。每筆選用的 `[[objects]]` 都須指定名稱和模型。機器人、物件與光源均可設定姿態，`xyz` 以公尺為單位，`rpy` 為固定軸 XYZ 旋轉，以弧度為單位。兩個向量預設都為零。重力單位為 m/s²，時間步長以秒為單位且須大於零。範例中的物理參數為預設值，地面預設為 `false`。

每筆 `[[light]]` 須指定名稱、類型（`directional`、`point` 或 `spot`）、三個介於 0 和 1 之間的 RGB 分量，以及布林值 `cast_shadows`。光源方向沿本地 −Z 軸。`outer_angle_rad` 為完整錐角，以弧度為單位且須大於零，僅限聚光燈使用且必填。未知鍵與無效值會回報欄位路徑。

## Gazebo 感測器

使用 `--sensors` 時，每個感測器都掛在指定的 URDF link 座標系上。world 載入對應的感測器系統後，資料會發布到 `<模型名稱>/<感測器名稱>`。若光達水平掃描有 `N` 個取樣點，角度跨度與整圈的差小於一步（`2π/N`），最後一點的角度為 `min_angle + 2π - 2π/N`。部分掃描保留設定的兩個端點。

## Isaac Sim 的已知限制

在 PhysX 6.2 中，若 `Cube` 地面的半厚度為 0.025–0.1 m，且寬度至少為 40 m，`UsdGeom.Cylinder` 碰撞體就不會與地面產生接觸。使用這種碰撞體的車輪可能空轉，機器人無法前進。PhysX 內部的根本原因尚未確認。

建議地面使用 `UsdGeom.Plane`、零厚度的 `UsdGeom.Mesh` 平面，或半厚度至少為 0.25 m 的 `Cube`。若場景只能使用薄 `Cube` 地面，請啟用執行階段設定 `/physics/collisionApproximateCylinders=true`。

轉換器將 URDF 的 `continuous` 關節匯出為旋轉關節，不設定有限的角度上下限。關節可以連續轉動多圈，但 PhysX 會將回報的角度折回到 ±2π 弧度範圍內。

## Isaac USD 輸出結構

請開啟 `OUT/<機器人名稱>.usda`，搬移時一併保留同層的 `Payload/` 目錄。根圖層透過 payload 載入 `Payload/Contents.usda`，沿用 urdf-usd-converter 0.4.0 的原生分層。[結構決議與輸出範例](https://github.com/ycpss91255-lab/asset_converter/issues/80#issuecomment-7526724900)

| `Payload/` 內的檔案 | 內容 |
| --- | --- |
| `Contents.usda` | 組合物理、幾何及模型使用的材質圖層。 |
| `Geometry.usda` | 按連桿階層放置視覺與碰撞幾何。 |
| `GeometryLibrary.usdc` | 儲存幾何圖層可重複引用的網格資料。 |
| `Materials.usda` | 引用材質定義，並將材質綁定到視覺幾何。 |
| `MaterialsLibrary.usdc` | 儲存可重複引用的材質與著色器定義。 |
| `Physics.usda` | 定義剛體、質量與慣性、關節、關節系統根節點及碰撞 API。USD Physics 與 Newton 的屬性寫在同一層。 |

模型用到的網格與材質決定會產生哪些共用圖層。只使用基本幾何形狀時，`Payload/` 內可能只有組合、幾何與物理圖層。

## 網格格式與顏色

要保留視覺顏色請使用 DAE（COLLADA）網格：DAE 材質的 diffuse 顏色會以綁定 material 的形式保留在 USD 中，`.dae` 參考（含 `package://`）不會被降級成 STL。STL 沒有顏色，顏色須在 USD 端另外套用。只帶 diffuse 顏色（不含 PBR 的 roughness / metallic），轉換器以線性色彩空間儲存。

## 授權條款

[Apache-2.0](LICENSE)
