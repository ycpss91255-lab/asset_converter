# Tilt tray

This Apache-2.0 test robot uses two meshes made for this repository. The stand carries the red triangular marker from `../dae/red_cube.dae`. The moving tray uses the 0.40 m wide U-channel from `../cavity.obj` for both its visual and its named `channel` collider.

From the checkout root inside the converter container, run the following command. The package root `..` is relative to the xacro file and contains both meshes.

```bash
python -m asset_converter model test/pytest/fixtures/tilt_tray/tilt_tray.urdf.xacro \
    --target isaac --package test_meshes=.. \
    --actuation test/pytest/fixtures/tilt_tray/actuation.toml \
    --contact test/pytest/fixtures/tilt_tray/contact.toml -o out/tilt_tray
```

Open `out/tilt_tray/tilt_tray.usda` with its sibling `Payload/` directory in place.
