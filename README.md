# asset_converter

URDF + TOML to USD conversion tooling. Supplements the official urdf-usd-converter with: DriveAPI from TOML, sensor prim creation, world link handling (fixed vs floating), concave collision pre-processing.

## Current status

Early stage. Contains design (issue #1) and sensor seed code from the isaac repo.

## Sensor seed code

Extracted from ycpss91255-lab/isaac @ c068e3a. The sensor creation code (Camera / LiDAR / IMU USD prims) will be refactored into a clean API.

See [SOURCE.md](SOURCE.md) for seed file provenance and layer split.

The seed's validation logic is covered by pytest in `devel-test` (`test/pytest/unit/test_sensor_validation.py`), and a syntax error in `seed/` fails the build. The Isaac Sim side (`setup_sensor` etc.) is reference code, not under functional test.

## Mesh formats and color

To keep visual color, use DAE (COLLADA) meshes: the DAE material diffuse color is preserved in the USD as a bound material, and `.dae` references (including `package://`) are never downgraded to STL. STL carries no color; apply color on the USD side separately. Only the diffuse color is carried (no PBR roughness / metallic); the converter stores it in linear color space.

## License

[Apache-2.0](LICENSE)
