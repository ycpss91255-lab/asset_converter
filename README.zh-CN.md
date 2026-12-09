# asset_converter

URDF + TOML 转 USD 转换工具。在官方 urdf-usd-converter 基础上补充：TOML 驱动的 DriveAPI、传感器 prim 创建、world link 处理（fixed vs floating）、碰撞网格近似设置。

## 当前状态

早期阶段。包含设计规划（issue #1）及从 isaac repo 提取的传感器种子代码。

## 传感器种子代码

从 ycpss91255-lab/isaac @ c068e3a 提取。传感器创建代码（Camera / LiDAR / IMU USD prims）将在后续重构为干净的 API。

详见 [SOURCE.md](SOURCE.md) 了解种子文件的来源与 layer 切分。

种子代码的验证逻辑由 `devel-test` 内的 pytest 覆盖（`test/pytest/unit/test_sensor_validation.py`），`seed/` 出现语法错误会让构建失败。需要 Isaac Sim 的部分（`setup_sensor` 等）是参考代码，不在功能测试范围内。

## 用法

将 URDF 或 xacro 模型转换为分层 USD。

```bash
just docker run -- python -m asset_converter model robot.urdf.xacro --target isaac -o OUT \
    [--package NAME=PATH]... \
    [--xacro-arg name:=value]... \
    [--actuation config/actuation.toml] \
    [--sensors config/sensors.toml [--sensor-root DIR]] \
    [--contact config/contact.toml] \
    [--variants config/variants.toml]
```

- `--target` 指定后端，为必填参数。`isaac` 写出 USD。`gazebo` 使用 `gz sdf -p` 转换 URDF，通过 `gz sdf -k` 验证后，在 `OUT/<模型名称>/` 写入 `model.sdf`、`model.config` 并创建 `meshes/` 目录。Mesh URI 沿用解析器输出的值。
- Gazebo 需要在 `PATH` 中找到 `gz`。模型沿用解析器输出的 SDF 版本（Harmonic 为 1.11，Ionic 为 1.12）。Ionic 还需安装 `sdformat15-cli`。每个 URDF link 都需要 `<inertial>` 元素。
- `just docker run -- python -m asset_converter model robot.urdf --target mujoco -o OUT` 会生成 `OUT/robot.xml`，并复制模型引用的网格文件。
- Isaac、Gazebo 和 MuJoCo 均支持 `.urdf`、`.urdf.xacro` 和 `.xacro`。转换镜像使用官方 Python 包将 xacro 展开为临时 URDF，再执行预检。普通 URDF 直接进入预检。
- `--package NAME=PATH` 将 `$(find NAME)` 和 `package://NAME/` 映射到同一个软件包目录。软件包根目录和网格的相对路径以入口模型所在目录为基准。每个软件包分别指定一次。
- 每个需要覆盖的参数各用一次 `--xacro-arg name:=value`，例如 `--xacro-arg position:=rear --xacro-arg device:=lidar`。省略的参数使用 xacro 声明的默认值。
- TOML 文件均为可选，不会自动搜索。
- Exit code：`0` 成功；`1` 转换或验证失败（消息指出文件或字段，不打印 traceback，不留输出）；`2` 用法错误。

### 传感器模型引用

在 schema 1.1 中，每个 `[[sensor]]` 指定传感器名称、xacro 展开后的 URDF link，以及相对于 `--sensor-root DIR` 的模型路径。D455 测试用例以 `--xacro-arg name:=front_cam` 展开后使用以下配置。

```toml
schema_version = "1.1"

[[sensor]]
name = "front_cam"
link = "front_cam_link"
model = "sensor/realsense/d455"
```

转换器从 `DIR/sensor/realsense/d455/config/sensor.toml` 读取规格。模型文件的顶层沿用 schema 1.0 的 `type`、`update_rate_hz`、各类型专属字段和可选的 `[extras]`。schema 1.0 仍支持直接在机器人的传感器条目中填写规格。模型文件格式目前以本仓库的测试 fixture 为准，待 sim_asset#100 确认。

### 模型单位检查

所有后端都会预检视觉网格和碰撞网格。应用 URDF 的 mesh scale 后，如果包围盒任一轴的长度超过 50 m，或三个轴的长度都小于 1 mm，预检会报错。对于以毫米导出的 STL，可设置 `scale="0.001 0.001 0.001"`，将坐标换算为米。

连杆质量超过 10000 kg 时也会报错。如果连杆上每个碰撞体的包围盒体积都可测量且大于零，预检会将连杆质量除以这些体积的总和。比值超过 1,000,000 kg/m³ 时，请检查质量和长度单位。

确认模型尺寸和质量正确后，可在 `model` 中添加 `--skip-unit-check` 跳过单位检查。其余预检照常执行。三个后端都会在 stderr 提示已跳过检查，并将 `"skipped_checks": ["unit"]` 写入 `OUT/conversion_report.json`。

### 碰撞网格近似方式

在 `--contact config/contact.toml` 中，`approximation` 可设为 `convex_hull`（默认）、`convex_decomposition` 或 `none`。具名 URDF 碰撞体的设置优先于连杆设置，其次才采用模型默认值。下例让托盘使用凸分解，只有边缘使用凸包。

```toml
schema_version = "1.0"

[collision.default]
approximation = "convex_hull"

[collision.link.tray]
approximation = "convex_decomposition"

[collision.link.tray.collision.rim]
approximation = "convex_hull"
```

Isaac 会将 `convexHull`、`convexDecomposition` 或 `none` 写入 `Payload/Physics.usda` 的 `physics:approximation`。原始三角网格（`none`）仅适用于静态或运动学刚体。对基本形状指定此字段时会发出警告并跳过。

MuJoCo 对每个网格取凸包。若要保留凹槽，请在同一 URDF 连杆上提供多个预先分解的凸碰撞体。对单一网格指定另外两种设置会报告转换损失并终止。Gazebo 由物理引擎处理碰撞网格。要求凸包而默认 DART 保留凹面时，会在损失报告中记录差异；另外两种设置则记为由引擎决定。

### 颜色变体

使用 `--target isaac` 转换时，加上 `--variants config/variants.toml` 可在模型的 `defaultPrim` 上创建 USD `color` 变体集。此选项仅支持 Isaac。打开模型时默认选中 `wood`，切换变体即可更换 `bindings` 所列连杆的视觉材质。

TOML 格式暂定，正式格式以 sim_asset 的决定为准。下例假设 URDF 定义了 `deck` 连杆和 `enamel` 材质。每条绑定可指定 URDF 材质名称，也可用 `diffuse_rgb` 指定三个介于 0 到 1（含）之间的分量。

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

## 在 sim_asset CI 中验证模型

在转换器容器内运行以下命令。输入可以是 URDF 或 xacro，软件包路径和 TOML 文件应与转换时一致。有传感器配置时，加上 `--sensors config/sensors.toml`。

```bash
python -m asset_converter validate test/pytest/fixtures/tilt_tray/portable.urdf.xacro \
    --target all --package test_meshes=.. \
    --actuation test/pytest/fixtures/tilt_tray/actuation.toml \
    --contact test/pytest/fixtures/tilt_tray/contact.toml > validation.json
```

如果 schema 1.1 的传感器配置引用了模型，请用 `--sensor-root DIR` 指定转换时使用的根目录。`validate` 会根据每个 `model` 的值读取 `DIR/<model>/config/sensor.toml`。

```bash
python -m asset_converter validate robot.urdf --target gazebo \
    --sensors config/sensors.toml --sensor-root sensor_models > validation.json
```

默认目标是 `all`，也可以指定 `isaac`、`gazebo` 或 `mujoco`。命令在临时目录中转换并读回模型，比较连杆数、关节数、关节类型，以及每个连杆的质量和主惯性矩（相对容差 `1e-6`）。Gazebo 合并固定关节时，按合并后的总质量和相对于共同质心的惯性进行比较。

将 `validation.json` 保存为 CI 构建产物。标准错误输出会列出各目标的结果。退出码 `0` 表示全部通过，`1` 表示转换、读回或比较失败，`2` 表示命令参数有误。

## 从 SolidWorks 将自己的机器人转换为 USD

1. 从 SolidWorks 将装配体导出为 URDF 包。有颜色的外观网格应保留为带漫反射材质的 DAE 文件。需要保留开口的零件应单独导出碰撞网格。
2. 整理 URDF 或 xacro 时，确认尺寸使用米、质量使用千克、惯量使用 kg·m²，并核对各关节的转轴和行程限制。网格路径应指向包内的文件，例如 `package://my_robot/meshes/tray.dae`。
3. 在 `actuation.toml` 中填写驱动关节的 URDF 名称、`mode = "position"`、`kp_Nm_rad` 和 `kd_Nms_rad`。在 `contact.toml` 中将具名凹形碰撞网格的 `approximation` 设为 `"convex_decomposition"`。

在转换容器中切换到仓库根目录，即可运行倾斜托盘示例。

```bash
python -m asset_converter model test/pytest/fixtures/tilt_tray/tilt_tray.urdf.xacro \
    --target isaac --package test_meshes=.. \
    --actuation test/pytest/fixtures/tilt_tray/actuation.toml \
    --contact test/pytest/fixtures/tilt_tray/contact.toml -o out/tilt_tray
```

换成自己的机器人时，请替换模型和 TOML 路径，并将 `test_meshes=..` 改为网格 URI 中的包名及其相对于模型的目录。命令会展开 xacro、检查网格路径和质量，并打印根 USD 路径。示例的根文件是 `out/tilt_tray/tilt_tray.usda`，移动时须保留同级的 `Payload/` 目录。
各目标格式能保留哪些模型信息，见 [URDF 转换保真度评估（繁体中文）](doc/ingestion-fidelity.md)。

## 场景配置（`scene.toml`）

用 `--target` 选择 `isaac`、`gazebo` 或 `mujoco`。命令会校验场景和模型文件。场景中的物体和光源名称必须互不重复。

- 使用 Gazebo 时，每个 `model` 字段指向模型文件，例如 `robots/arm/model.sdf`。libsdformat 校验 world 和引用的模型后，命令会输出 `OUT/scene.sdf`。
- MuJoCo 会输出 `OUT/scene.xml`，并将转换损失记录在 `OUT/conversion_report.json`。
- Isaac 的场景输出尚未实现，命令会在校验后返回退出码 1（#228）。

```bash
just docker run -- python -m asset_converter scene scene.toml --target gazebo -o OUT --package sim_asset=/assets
```

模型路径相对于 `sim_asset` 挂载根目录（本例中为 `/assets`），默认为当前工作目录。`package://NAME/path` 使用对应的 `--package NAME=PATH` 解析。如果软件包根目录使用相对路径，则以 TOML 文件所在目录为基准。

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

版本 1 要求整数 `schema = 1` 和一个指定模型文件的 `[robot]`。每条可选的 `[[objects]]` 都必须指定名称和模型。机器人、物体和光源均可设置位姿，`xyz` 的单位为米，`rpy` 表示绕固定 XYZ 轴的旋转，单位为弧度。两个向量默认均为零。重力单位为 m/s²，时间步长以秒为单位且必须大于零。示例中的物理参数为默认值，地面默认为 `false`。

每条 `[[light]]` 都必须指定名称、类型（`directional`、`point` 或 `spot`）、三个介于 0 和 1 之间的 RGB 分量，以及布尔值 `cast_shadows`。光源方向沿局部 −Z 轴。`outer_angle_rad` 表示完整锥角，以弧度为单位且必须大于零，仅限聚光灯使用且必填。遇到未知键或无效值时会报告字段路径。

## Gazebo 传感器

使用 `--sensors` 时，每个传感器都挂在指定的 URDF link 坐标系上。world 加载对应的传感器系统后，数据会发布到 `<模型名称>/<传感器名称>`。若激光雷达水平扫描有 `N` 个采样点，角度跨度与整圈之差小于一步（`2π/N`），最后一点的角度为 `min_angle + 2π - 2π/N`。部分扫描保留配置的两个端点。

## Isaac Sim 的已知限制

在 PhysX 6.2 中，如果 `Cube` 地面的半厚度为 0.025–0.1 m，且宽度至少为 40 m，`UsdGeom.Cylinder` 碰撞体就不会与地面产生接触。使用这种碰撞体的车轮可能空转，机器人无法前进。PhysX 内部的根本原因尚未确认。

建议地面使用 `UsdGeom.Plane`、零厚度的 `UsdGeom.Mesh` 平面，或半厚度至少为 0.25 m 的 `Cube`。如果场景只能使用薄 `Cube` 地面，请启用运行时设置 `/physics/collisionApproximateCylinders=true`。

转换器将 URDF 的 `continuous` 关节导出为旋转关节，不设置有限的角度上下限。关节可以连续转动多圈，但 PhysX 会将返回的角度折回到 ±2π 弧度范围内。

## Isaac USD 输出结构

打开 `OUT/<机器人名称>.usda`，移动时请保留同级的 `Payload/` 目录。根图层通过 payload 加载 `Payload/Contents.usda`，沿用 urdf-usd-converter 0.4.0 的原生分层。[结构决议与输出示例](https://github.com/ycpss91255-lab/asset_converter/issues/80#issuecomment-7526724900)

| `Payload/` 中的文件 | 内容 |
| --- | --- |
| `Contents.usda` | 组合物理、几何及模型使用的材质图层。 |
| `Geometry.usda` | 按连杆层级放置视觉与碰撞几何。 |
| `GeometryLibrary.usdc` | 存储几何图层可重复引用的网格数据。 |
| `Materials.usda` | 引用材质定义，并将材质绑定到视觉几何。 |
| `MaterialsLibrary.usdc` | 存储可复用的材质与着色器定义。 |
| `Physics.usda` | 定义刚体、质量与惯性、关节、关节系统根节点及碰撞 API。USD Physics 与 Newton 的属性写在同一层。 |

模型用到的网格与材质决定会生成哪些库图层。只使用基本几何形状时，`Payload/` 中可能只有组合、几何与物理图层。

## 网格格式与颜色

要保留视觉颜色请使用 DAE（COLLADA）网格：DAE 材质的 diffuse 颜色会以绑定 material 的形式保留在 USD 中，`.dae` 引用（含 `package://`）不会被降级成 STL。STL 没有颜色，颜色须在 USD 端另外应用。只带 diffuse 颜色（不含 PBR 的 roughness / metallic），转换器以线性色彩空间存储。

## 许可证

[Apache-2.0](LICENSE)
