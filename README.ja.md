# asset_converter

URDF + TOML から USD への変換ツール。公式 urdf-usd-converter を補完し、TOML 駆動の DriveAPI、センサー prim 作成、world link 処理（fixed vs floating）、衝突メッシュの近似設定を追加。

## 現在の状態

初期段階。設計（issue #1）および isaac リポジトリから抽出したセンサーシードコードを含む。

## センサーシードコード

ycpss91255-lab/isaac @ c068e3a から抽出。センサー作成コード（Camera / LiDAR / IMU USD prims）は、今後クリーンな API にリファクタリング予定。

詳細は [SOURCE.md](SOURCE.md) を参照（シードファイルの出典とレイヤー分割）。

シードコードの検証ロジックは `devel-test` の pytest（`test/pytest/unit/test_sensor_validation.py`）でカバーされ、`seed/` に構文エラーがあるとビルドが失敗します。Isaac Sim が必要な部分（`setup_sensor` など）は参考コードであり、機能テストの対象外です。

## 使い方

URDF または xacro モデルを階層化 USD に変換します。

```bash
just docker run -- python -m asset_converter model robot.urdf.xacro --target isaac -o OUT \
    [--package NAME=PATH]... \
    [--xacro-arg name:=value]... \
    [--actuation config/actuation.toml] \
    [--sensors config/sensors.toml [--sensor-root DIR]] \
    [--contact config/contact.toml] \
    [--variants config/variants.toml]
```

- 必須の `--target` でバックエンドを指定します。`isaac` は USD を出力します。`gazebo` は `gz sdf -p` で URDF を変換し、`gz sdf -k` で検証してから `OUT/<モデル名>/` に `model.sdf`、`model.config` と `meshes/` ディレクトリを作成します。メッシュの URI にはパーサーの出力を使用します。
- Gazebo では `PATH` 上に `gz` が必要です。モデルはパーサーが出力した SDF バージョン（Harmonic は 1.11、Ionic は 1.12）を使用します。Ionic では `sdformat15-cli` もインストールしてください。各 URDF リンクには `<inertial>` 要素が必要です。
- `just docker run -- python -m asset_converter model robot.urdf --target mujoco -o OUT` は `OUT/robot.xml` を生成し、モデルが参照するメッシュをコピーします。
- Isaac、Gazebo、MuJoCo はいずれも `.urdf`、`.urdf.xacro`、`.xacro` を扱えます。変換用イメージ内の公式 Python パッケージで xacro を一時ディレクトリの URDF に展開してから事前検証を行います。通常の URDF はそのまま事前検証に進みます。
- `--package NAME=PATH` で `$(find NAME)` と `package://NAME/` に対応するパッケージディレクトリを指定します。パッケージルートとメッシュの相対パスは入力モデルのディレクトリを基準に解決します。パッケージごとに指定できます。
- 引数を上書きするには、引数ごとに `--xacro-arg name:=value` を指定します。例えば `--xacro-arg position:=rear --xacro-arg device:=lidar` です。省略した引数には xacro で宣言した既定値が使われます。
- TOML ファイルはすべて任意で、自動検索はしません。
- 終了コード：`0` 成功、`1` 変換または検証の失敗（メッセージにファイルまたはフィールドを表示、traceback なし、出力は残さない）、`2` 使い方の誤り。

### センサーモデルの参照

スキーマ 1.1 の各 `[[sensor]]` には、センサー名、xacro 展開後の URDF リンク、`--sensor-root DIR` からの相対モデルパスを指定します。D455 のテストでは `--xacro-arg name:=front_cam` で展開し、次の設定を使います。

```toml
schema_version = "1.1"

[[sensor]]
name = "front_cam"
link = "front_cam_link"
model = "sensor/realsense/d455"
```

変換時に `DIR/sensor/realsense/d455/config/sensor.toml` から仕様を読み込みます。モデルファイルのトップレベルにはスキーマ 1.0 と同じ `type`、`update_rate_hz`、種類別のフィールド、任意の `[extras]` を記述します。スキーマ 1.0 では従来どおりロボットのセンサー項目に仕様を直接記述できます。モデルファイルの形式はこのリポジトリのテスト用データに基づく暫定仕様で、sim_asset#100 での確認を待っています。

### モデルの単位チェック

どのターゲットでも、表示用と衝突判定用のメッシュを事前に検証します。URDF の mesh scale を適用した後、バウンディングボックスのいずれかの軸の長さが 50 m を超えるか、3 軸すべてが 1 mm 未満の場合はエラーになります。ミリメートルで書き出した STL には `scale="0.001 0.001 0.001"` を指定して、座標をメートルに換算してください。

リンクの質量が 10000 kg を超える場合もエラーになります。リンク上のすべての衝突形状についてバウンディングボックスの体積を計測でき、その体積がすべて正であれば、リンクの質量を体積の合計で割ります。この値が 1,000,000 kg/m³ を超える場合は、質量と長さの単位を確認してください。

モデルの寸法と質量を確認したうえで単位チェックを省略するには、`model` に `--skip-unit-check` を指定します。他の事前検証は通常どおり実行されます。どのバックエンドも、単位チェックを省略したことを標準エラー出力に表示し、`OUT/conversion_report.json` に `"skipped_checks": ["unit"]` を記録します。

### 衝突メッシュの近似

`--contact config/contact.toml` の `approximation` には `convex_hull`（既定値）、`convex_decomposition`、`none` を指定できます。名前付きの URDF collision に個別設定があればそれを優先し、次にリンクの設定、最後にモデルの既定値を使います。この例ではトレイに凸分解を指定し、縁だけを凸包にします。

```toml
schema_version = "1.0"

[collision.default]
approximation = "convex_hull"

[collision.link.tray]
approximation = "convex_decomposition"

[collision.link.tray.collision.rim]
approximation = "convex_hull"
```

Isaac は `Payload/Physics.usda` の `physics:approximation` に `convexHull`、`convexDecomposition`、`none` を書き込みます。元の三角形メッシュ（`none`）を使えるのは静的またはキネマティックな剛体だけです。プリミティブに指定すると警告が出て、その指定はスキップされます。

MuJoCo はメッシュごとに凸包を使います。くぼみを表現するには、あらかじめ凸形状に分割し、同じ URDF リンクに複数の collision として記述してください。単一のメッシュに凸包以外を指定すると、変換損失が報告され、変換が終了します。Gazebo の衝突形状は物理エンジンが決めます。凸包を指定しても既定の DART が凹形状を保持する場合はその差を、残りの二つの設定では挙動がエンジンに依存することを損失レポートに記録します。

### カラーバリアント

`--target isaac` での変換時に `--variants config/variants.toml` を指定すると、モデルの `defaultPrim` に USD のバリアントセット `color` が追加されます。このオプションは Isaac 専用です。モデルを開いたときは `wood` が選択されます。バリアントを切り替えると、`bindings` に列挙したリンクの表示用マテリアルが変わります。

TOML 形式は暫定です。正式な形式は sim_asset の決定に従います。次の例では、URDF にリンク `deck` とマテリアル `enamel` が定義されているものとします。各バインディングには URDF のマテリアル名、または 0 以上 1 以下の 3 成分からなる `diffuse_rgb` を指定できます。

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

## sim_asset CI でのモデル検証

コンバーターのコンテナ内で次のコマンドを実行します。URDF または xacro を指定し、変換時と同じパッケージルートと TOML ファイルを渡します。センサーの設定がある場合は `--sensors config/sensors.toml` を追加します。

```bash
python -m asset_converter validate test/pytest/fixtures/tilt_tray/portable.urdf.xacro \
    --target all --package test_meshes=.. \
    --actuation test/pytest/fixtures/tilt_tray/actuation.toml \
    --contact test/pytest/fixtures/tilt_tray/contact.toml > validation.json
```

スキーマ 1.1 のセンサー設定でモデルを参照する場合は、変換時と同じ `--sensor-root DIR` を指定します。`validate` は各 `model` に対応する `DIR/<model>/config/sensor.toml` を読み込みます。

```bash
python -m asset_converter validate robot.urdf --target gazebo \
    --sensors config/sensors.toml --sensor-root sensor_models > validation.json
```

既定の対象は `all` です。個別に検証する場合は `isaac`、`gazebo`、`mujoco` のいずれかを指定します。一時ディレクトリに変換したモデルを読み戻し、リンク数、関節数、関節の種類、リンクごとの質量と主慣性モーメント（相対許容誤差 `1e-6`）を比較します。Gazebo が固定関節を統合した場合は、合成重心まわりの慣性と合計質量を使います。

`validation.json` を CI の成果物として保存します。標準エラー出力には対象ごとの要約が表示されます。終了コードは全項目の合格が `0`、変換・読み戻し・比較の失敗が `1`、引数の誤りが `2` です。

## SolidWorks から自作ロボットを USD に変換する

1. SolidWorks のアセンブリを URDF パッケージとしてエクスポートします。色を残す外観メッシュは拡散色を持つ DAE 形式で保存します。開口部を残したい部品には、衝突判定用のメッシュを別に用意します。
2. URDF または xacro を整理し、寸法がメートル、質量がキログラム、慣性モーメントが kg·m² であることを確認します。各関節の回転軸と可動範囲を確認し、メッシュを `package://my_robot/meshes/tray.dae` のようなパッケージ内のパスで指定します。
3. `actuation.toml` に駆動する関節の URDF 名、`mode = "position"`、`kp_Nm_rad`、`kd_Nms_rad` を指定します。`contact.toml` では、名前を付けた凹形状の衝突メッシュに `approximation = "convex_decomposition"` を指定します。

傾斜トレイの例は、変換用コンテナ内のリポジトリルートで実行できます。

```bash
python -m asset_converter model test/pytest/fixtures/tilt_tray/tilt_tray.urdf.xacro \
    --target isaac --package test_meshes=.. \
    --actuation test/pytest/fixtures/tilt_tray/actuation.toml \
    --contact test/pytest/fixtures/tilt_tray/contact.toml -o out/tilt_tray
```

自分のロボットではモデルと TOML のパスを差し替え、`test_meshes=..` をメッシュ URI のパッケージ名とモデルからの相対ディレクトリに置き換えます。コマンドは xacro を展開し、メッシュの参照先と質量を検査して、ルート USD のパスを表示します。この例では `out/tilt_tray/tilt_tray.usda` を開きます。移動するときは同じ階層の `Payload/` ディレクトリも一緒に移動してください。
各ターゲットで保持される情報は、[URDF 変換の再現性評価（繁体字中国語）](doc/ingestion-fidelity.md)を参照してください。

## シーンの構成（`scene.toml`）

`--target` で `isaac`、`gazebo`、`mujoco` のいずれかを指定します。コマンドはシーンとモデルファイルを検証します。シーン内のオブジェクト名と光源名は互いに重複しないように指定します。

- Gazebo では各 `model` にモデルファイルのパス（例 `robots/arm/model.sdf`）を指定します。libsdformat がワールドと参照先のモデルを検証すると、コマンドは `OUT/scene.sdf` を出力します。
- MuJoCo は `OUT/scene.xml` を出力し、変換時に失われる情報を `OUT/conversion_report.json` に記録します。
- Isaac のシーン出力は未実装のため、検証後に終了コード 1 を返します（#228）。

```bash
just docker run -- python -m asset_converter scene scene.toml --target gazebo -o OUT --package sim_asset=/assets
```

モデルの相対パスは `sim_asset` のマウントルート（例では `/assets`）を基準とし、省略時は作業ディレクトリが基準になります。`package://NAME/path` は対応する `--package NAME=PATH` で解決します。パッケージのルートに相対パスを指定した場合は TOML ファイルのディレクトリが基準です。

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

バージョン 1 では整数の `schema = 1` と、モデルファイルを指定した `[robot]` が一つ必要です。`[[objects]]` を追加する場合は各要素に名前とモデルを指定します。ロボット、物体、光源の姿勢は位置 `xyz`（m）と固定軸 XYZ の回転 `rpy`（rad）で表し、どちらも既定値はゼロベクトルです。重力の単位は m/s²、正の時間刻みの単位は秒です。例の物理パラメーターは既定値で、地面の既定値は `false` です。

各 `[[light]]` には名前、種類（`directional`、`point`、`spot`）、0〜1 の RGB 3 成分、真偽値 `cast_shadows` を指定します。光源の方向はローカル座標の −Z 軸です。`outer_angle_rad` は光円錐の全開き角を正のラジアン値で指定する項目で、スポットライトでのみ使用でき、その場合は必須です。未知のキーや不正な値があると、該当フィールドのパスを含むエラーを返します。

## Gazebo センサー

`--sensors` を指定すると、各センサーは対応する URDF リンクの座標系に配置されます。ワールドが対応するセンサーシステムを読み込むと、データは `<モデル名>/<センサー名>` に配信されます。水平 LiDAR スキャンのサンプル数が `N` で、走査角と全周との差が 1 ステップ（`2π/N`）未満の場合、最後のサンプルの角度は `min_angle + 2π - 2π/N` です。部分スキャンでは設定した両端の角度を使います。

## Isaac Sim の既知の制限

PhysX 6.2 では、地面に使う `Cube` の厚さの半分が 0.025–0.1 m で、幅が 40 m 以上の場合、`UsdGeom.Cylinder` コライダーと地面との接触が発生しません。このコライダーを使う車輪が空転し、ロボットが前進できないことがあります。PhysX 内部の根本原因はまだ特定されていません。

地面には `UsdGeom.Plane`、厚さゼロの `UsdGeom.Mesh` 平面、または厚さの半分が 0.25 m 以上の `Cube` を使用してください。薄い `Cube` を地面に使う必要がある場合は、実行時設定 `/physics/collisionApproximateCylinders=true` を有効にしてください。

コンバーターは URDF の `continuous` 関節を、回転角に有限の上下限を設けずに出力します。関節は何回転でもできますが、PhysX が返す角度は ±2π ラジアンの範囲に折り返されます。

## Isaac 向け USD の出力構成

`OUT/<ロボット名>.usda` を開きます。移動するときは同じ階層の `Payload/` ディレクトリも一緒に移してください。ルートレイヤーは `Payload/Contents.usda` をペイロードとして読み込み、urdf-usd-converter 0.4.0 本来のレイヤー構成を使います。[構成の決定理由と出力例](https://github.com/ycpss91255-lab/asset_converter/issues/80#issuecomment-7526724900)

| `Payload/` 内のファイル | 内容 |
| --- | --- |
| `Contents.usda` | 物理、ジオメトリ、モデルで使うマテリアルの各レイヤーを合成します。 |
| `Geometry.usda` | リンク階層に沿って表示用と衝突判定用の形状を配置します。 |
| `GeometryLibrary.usdc` | ジオメトリレイヤーが再利用するメッシュデータを格納します。 |
| `Materials.usda` | マテリアル定義を参照し、表示用の形状に割り当てます。 |
| `MaterialsLibrary.usdc` | 再利用可能なマテリアルとシェーダーの定義を格納します。 |
| `Physics.usda` | 剛体、質量と慣性、ジョイント、アーティキュレーションルート、衝突 API を定義します。USD Physics と Newton の属性はこのレイヤーに格納されます。 |

ライブラリの有無はモデルのメッシュとマテリアルによって決まります。基本形状のみの場合、`Payload/` の中身は合成、ジオメトリ、物理の各レイヤーだけになることがあります。

## メッシュ形式と色

見た目の色を保持するには DAE（COLLADA）メッシュを使用してください。DAE マテリアルの diffuse 色は、バインドされた material として USD に保持され、`.dae` 参照（`package://` を含む）が STL にダウングレードされることはありません。STL には色がないため、色は USD 側で別途適用します。扱うのは diffuse 色のみ（PBR の roughness / metallic は対象外）で、コンバーターはリニア色空間で保存します。

## ライセンス

[Apache-2.0](LICENSE)
