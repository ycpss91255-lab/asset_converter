# asset_converter

URDF + TOML to USD conversion tooling. Supplements the official urdf-usd-converter with: DriveAPI from TOML, sensor prim creation, world link handling (fixed vs floating), mesh collision approximation.

## Current status

Early stage. Contains design (issue #1) and sensor seed code from the isaac repo.

## Sensor seed code

Extracted from ycpss91255-lab/isaac @ c068e3a. The sensor creation code (Camera / LiDAR / IMU USD prims) will be refactored into a clean API.

See [SOURCE.md](SOURCE.md) for seed file provenance and layer split.

The seed's validation logic is covered by pytest in `devel-test` (`test/pytest/unit/test_sensor_validation.py`), and a syntax error in `seed/` fails the build. The Isaac Sim side (`setup_sensor` etc.) is reference code, not under functional test.

## Usage

Convert a URDF or xacro model to layered USD.

```bash
just docker run -- python -m asset_converter model robot.urdf.xacro --target isaac -o OUT \
    [--package NAME=PATH]... \
    [--xacro-arg name:=value]... \
    [--actuation config/actuation.toml] \
    [--sensors config/sensors.toml [--sensor-root DIR]] \
    [--contact config/contact.toml] \
    [--variants config/variants.toml]
```

- `--target` is required. `isaac` writes USD. `gazebo` uses `gz sdf -p` to convert a URDF and `gz sdf -k` to validate the model before publishing `OUT/<model-name>/model.sdf`, `model.config`, and a `meshes/` directory. Mesh URIs are kept as emitted by the parser.
- Gazebo requires `gz` on `PATH`. The model uses the parser's SDF version (1.11 on Harmonic, 1.12 on Ionic). Ionic also requires `sdformat15-cli`. Each URDF link needs an `<inertial>` element.
- `just docker run -- python -m asset_converter model robot.urdf --target mujoco -o OUT` writes `OUT/robot.xml` and any referenced meshes.
- Isaac, Gazebo and MuJoCo accept `.urdf`, `.urdf.xacro` and `.xacro`. For xacro inputs, the converter image runs the official Python package before preflight and keeps the expanded URDF in a temporary directory. Plain URDFs go directly to preflight.
- `--package NAME=PATH` maps both `$(find NAME)` and `package://NAME/` to a package directory. Relative package roots and relative mesh paths use the entry model’s directory. Repeat the flag for each package.
- Use `--xacro-arg name:=value` once per override, for example `--xacro-arg position:=rear --xacro-arg device:=lidar`. Omitted arguments use the defaults declared in the xacro.
- The TOML files are optional and are never searched for automatically.
- Exit codes: `0` success; `1` conversion or validation failure (message names the file or field, no traceback, no output left behind); `2` usage error.

### Sensor model references

In schema 1.1, each `[[sensor]]` gives the mount name, its expanded URDF link and a model path relative to `--sensor-root DIR`. With `--xacro-arg name:=front_cam`, the D455 fixture uses this mount.

```toml
schema_version = "1.1"

[[sensor]]
name = "front_cam"
link = "front_cam_link"
model = "sensor/realsense/d455"
```

The converter reads `DIR/sensor/realsense/d455/config/sensor.toml`. The model file contains the schema 1.0 specification fields at the top level, including `type`, `update_rate_hz`, the per-type fields and optional `[extras]`. Schema 1.0 manifests can still specify these fields inline. The model file format is based on repository fixtures and awaits confirmation in sim_asset#100.

### Model unit checks

Preflight checks visual and collision meshes for every target. After applying the URDF mesh scale, it rejects a bounding box if any axis exceeds 50 m or if all three axes are shorter than 1 mm. For an STL exported in millimetres, set `scale="0.001 0.001 0.001"` on the mesh to convert its coordinates to metres.

A link mass above 10000 kg also fails preflight. When every collision on a link has a measurable, positive bounding-box volume, preflight divides the link mass by the sum of those volumes. A ratio above 1,000,000 kg/m³ flags a possible mass or length unit error.

For a model whose dimensions and masses you have verified, pass `--skip-unit-check` to `model`. Other preflight checks still run. All three backends record the override on stderr and in `OUT/conversion_report.json` as `"skipped_checks": ["unit"]`.

### Mesh collision approximation

In `--contact config/contact.toml`, set `approximation` to `convex_hull` (the default), `convex_decomposition`, or `none`. A named URDF collision overrides its link setting, which overrides the model default. In this example, the tray requests decomposition except for its rim.

```toml
schema_version = "1.0"

[collision.default]
approximation = "convex_hull"

[collision.link.tray]
approximation = "convex_decomposition"

[collision.link.tray.collision.rim]
approximation = "convex_hull"
```

Isaac writes `convexHull`, `convexDecomposition`, or `none` to `physics:approximation` in `Payload/Physics.usda`. The raw triangle mesh (`none`) requires a static or kinematic body. An explicit setting on a primitive produces a warning.

MuJoCo uses each mesh’s convex hull. For a non-hull request, supply the concave part as multiple convex URDF collision pieces on the same link. A single mesh produces a conversion loss and an error. Gazebo leaves mesh collisions to its physics engine. The loss report records that default DART retains concavity when a hull was requested, and records engine-dependent behavior for the other two settings.

### Color variants

Use `--variants config/variants.toml` with `--target isaac` to add a USD `color` variant set to the model’s `defaultPrim`. Only the Isaac target supports this option. The model opens with `wood` selected. Switching variants changes the visual material on the links listed in `bindings`.

The TOML format is provisional. The final format will follow sim_asset’s decision. This example assumes the URDF defines a link named `deck` and a material named `enamel`. Each binding accepts either a URDF material name or `diffuse_rgb` with three components in the range [0, 1].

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

## Validate models in sim_asset CI

Run this command inside the converter image. Use a URDF or xacro and supply the same package roots and TOML files used for conversion. If the model has a sensor sidecar, add `--sensors config/sensors.toml`.

```bash
python -m asset_converter validate test/pytest/fixtures/tilt_tray/portable.urdf.xacro \
    --target all --package test_meshes=.. \
    --actuation test/pytest/fixtures/tilt_tray/actuation.toml \
    --contact test/pytest/fixtures/tilt_tray/contact.toml > validation.json
```

If your schema 1.1 sensor file references models, pass the same `--sensor-root DIR` used for conversion. For each `model` entry, `validate` reads `DIR/<model>/config/sensor.toml`.

```bash
python -m asset_converter validate robot.urdf --target gazebo \
    --sensors config/sensors.toml --sensor-root sensor_models > validation.json
```

The default target is `all`. Select `isaac`, `gazebo`, or `mujoco` to check one backend. Each backend converts into a temporary directory. The validator reads the published model and checks link and joint counts, joint types, and each link’s mass and principal moments of inertia (relative tolerance `1e-6`). When Gazebo merges fixed links, the comparison combines their mass and inertia about their shared center of mass.

Archive `validation.json` as a CI artifact. Standard error carries a summary for each target. Exit code `0` means every check passed, `1` means a conversion, readback, or comparison failed, and `2` indicates invalid arguments.

## Convert your own robot from SolidWorks to USD

1. Export the SolidWorks assembly as a URDF package. Keep a DAE mesh with a diffuse material for each colored visual. Export a separate collision mesh for any part whose opening must stay clear.
2. In the URDF or xacro, use metres for geometry, kilograms for mass and kg·m² for inertia. Check each joint's axis and limits. Point mesh filenames at the package, for example `package://my_robot/meshes/tray.dae`.
3. In `actuation.toml`, give the driven joint's URDF name, `mode = "position"`, `kp_Nm_rad` and `kd_Nms_rad`. In `contact.toml`, set `approximation = "convex_decomposition"` on the named concave mesh collision.

Run this tilt-tray example from the checkout root inside the converter container.

```bash
python -m asset_converter model test/pytest/fixtures/tilt_tray/tilt_tray.urdf.xacro \
    --target isaac --package test_meshes=.. \
    --actuation test/pytest/fixtures/tilt_tray/actuation.toml \
    --contact test/pytest/fixtures/tilt_tray/contact.toml -o out/tilt_tray
```

For your own robot, substitute the model and TOML paths and replace `test_meshes=..` with the package name from your mesh URIs and its directory relative to the model. The command expands xacro, checks mesh references and masses, and prints the root USD path. For the example, open `out/tilt_tray/tilt_tray.usda` and keep the adjacent `Payload/` directory with it.
See the [URDF conversion fidelity assessment (Traditional Chinese)](doc/ingestion-fidelity.md) for what each target preserves.

## Scene layout (`scene.toml`)

Choose `isaac`, `gazebo` or `mujoco` with `--target`. The command validates the scene and its model files. Object and light names must be unique across the scene.

- For Gazebo, point each model entry at its model file, such as `robots/arm/model.sdf`. The command writes `OUT/scene.sdf` after libsdformat validates the world and its includes.
- MuJoCo writes `OUT/scene.xml` and records conversion losses in `OUT/conversion_report.json`.
- Isaac exits with code 1 after validation while its scene emitter is pending (#228).

```bash
just docker run -- python -m asset_converter scene scene.toml --target gazebo -o OUT --package sim_asset=/assets
```

Model paths start at the `sim_asset` mount root (here `/assets`), which defaults to the working directory. A `package://NAME/path` reference uses the matching `--package NAME=PATH`. Relative package roots start at the directory containing the TOML file.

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

Schema 1 requires the integer `schema = 1` and one `[robot]` with a model file. Each optional `[[objects]]` entry requires a name and model. Robots, objects and lights accept a pose with `xyz` in metres and fixed-axis XYZ `rpy` in radians. Both vectors default to zero. Gravity is in m/s² and the positive time step is in seconds. The example shows the physics defaults. Ground defaults to false.

Each `[[light]]` requires a name, a type (`directional`, `point` or `spot`), three RGB components in [0, 1] and an explicit boolean `cast_shadows`. Light direction follows local −Z. Only spot lights accept and require `outer_angle_rad`, the positive full cone angle in radians. Unknown keys and invalid values produce errors with the field path.

## Gazebo sensors

With `--sensors`, each sensor is mounted in its URDF link frame and publishes on `<model>/<sensor>` when the world loads the corresponding sensor system. For a horizontal lidar scan with `N` samples, a span within one step (`2π/N`) of a full turn uses `min_angle + 2π - 2π/N` as its last angle. Partial scans keep both configured endpoints.

## Known limitations in Isaac Sim

In PhysX 6.2, a `UsdGeom.Cylinder` collider makes no contact with a `Cube` ground collider that has a half-thickness of 0.025–0.1 m and a width of at least 40 m. A wheel with this collider can spin without moving the robot forward. The root cause in PhysX is still unconfirmed.

Use a `UsdGeom.Plane`, a zero-thickness `UsdGeom.Mesh` plane, or a `Cube` with a half-thickness of at least 0.25 m for the ground. If the scene requires a thin `Cube`, enable the runtime setting `/physics/collisionApproximateCylinders=true`.

The converter exports a URDF `continuous` joint as a revolute joint without finite angular position limits. The joint can rotate through multiple turns, but PhysX wraps the reported angle within ±2π radians.

## Isaac USD output

Open `OUT/<robot-name>.usda` and keep its sibling `Payload/` directory with it. The root layer loads `Payload/Contents.usda` as a payload. The converter keeps the native urdf-usd-converter 0.4.0 layout. [Structure decision and example output](https://github.com/ycpss91255-lab/asset_converter/issues/80#issuecomment-7526724900)

| File in `Payload/` | Contents |
| --- | --- |
| `Contents.usda` | Composes the physics, geometry, and available material layers. |
| `Geometry.usda` | Places visual and collision shapes in the link hierarchy. |
| `GeometryLibrary.usdc` | Stores reusable mesh data referenced by the geometry layer. |
| `Materials.usda` | References material definitions and binds them to visual geometry. |
| `MaterialsLibrary.usdc` | Stores reusable material and shader definitions. |
| `Physics.usda` | Defines rigid bodies, mass and inertia, joints, articulation roots, and collision APIs. USD Physics and Newton attributes share this layer. |

Meshes and materials determine which libraries are present. With primitive shapes alone, the package can contain just the contents, geometry, and physics layers under `Payload/`.

## Mesh formats and color

To keep visual color, use DAE (COLLADA) meshes: the DAE material diffuse color is preserved in the USD as a bound material, and `.dae` references (including `package://`) are never downgraded to STL. STL carries no color; apply color on the USD side separately. Only the diffuse color is carried (no PBR roughness / metallic); the converter stores it in linear color space.

## License

[Apache-2.0](LICENSE)
