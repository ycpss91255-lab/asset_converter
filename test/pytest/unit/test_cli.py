import math
import re
import subprocess
import sys
from pathlib import Path
from textwrap import dedent

import pytest
from pxr import Usd, UsdGeom, UsdPhysics

from asset_converter.cli import main
from asset_converter.convert import ConvertError, convert_urdf

_INERTIAL = (
    '<inertial><mass value="1"/>'
    '<inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial>'
)
_URDF = f"""<?xml version="1.0"?>
<robot name="r">
  <link name="base_link">{_INERTIAL}</link>
  <link name="a">{_INERTIAL}</link>
  <joint name="rj" type="revolute"><parent link="base_link"/><child link="a"/>
    <axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="10" velocity="1"/>
  </joint>
</robot>"""


@pytest.fixture
def urdf(tmp_path):
    p = tmp_path / "r.urdf"
    p.write_text(_URDF)
    return p


def test_model_isaac_success(urdf, tmp_path, capsys):
    out = tmp_path / "out"
    assert main(["model", str(urdf), "--target", "isaac", "-o", str(out)]) == 0
    assert (out / "r.usda").is_file()
    assert str(out / "r.usda") in capsys.readouterr().out


def _isaac_depth_and_drive_args(urdf, out):
    sensors = urdf.with_name("sensors.toml")
    sensors.write_text(
        'schema_version = "1.0"\n[[sensor]]\nname = "front"\ntype = "depth_camera"\n'
        'link = "base_link"\nupdate_rate_hz = 30\nwidth_px = 640\nheight_px = 480\n'
        'horizontal_fov_rad = 1.0\nclip_near_m = 0.1\nclip_far_m = 20.0\n'
        'depth_min_m = 0.25\ndepth_max_m = 7.5\n'
    )
    actuation = urdf.with_name("actuation.toml")
    actuation.write_text(
        'schema_version = "1.0"\n[[joint]]\njoint = "rj"\nmode = "position"\n'
        'kp_Nm_rad = 100\nkd_Nms_rad = 4\n[joint.extras]\narmature_kgm2 = 0.012\n'
    )
    return ["model", str(urdf), "--target", "isaac", "-o", str(out),
            "--sensors", str(sensors), "--actuation", str(actuation)]


@pytest.mark.parametrize("strict", [False, True], ids=["normal", "strict"])
def test_isaac_reports_only_depth_range_losses(urdf, tmp_path, capsys, strict):
    out = tmp_path / "out"
    args = _isaac_depth_and_drive_args(urdf, out)
    inputs = set(tmp_path.iterdir())
    rc = main([*args, "--strict"] if strict else args)
    captured = capsys.readouterr()
    if strict:
        assert rc == 1, captured.err
        assert set(tmp_path.iterdir()) == inputs
    else:
        assert rc == 0, captured.err
        stage = Usd.Stage.Open(str(out / "r.usda"))
        camera, = [p for p in stage.Traverse() if p.IsA(UsdGeom.Camera)]
        clipping = UsdGeom.Camera(camera).GetClippingRangeAttr().Get()
        assert tuple(clipping) == pytest.approx((0.1, 20.0))
        for prim in stage.Traverse():
            for name in ("minDistance", "maxDistance"):
                attr = prim.GetAttribute(f"omni:rtx:post:depthSensor:{name}")
                assert not (attr and attr.HasAuthoredValueOpinion())

    losses = [line for line in captured.err.splitlines() if line.startswith("conversion-loss:")]
    reason = ("depthSensor:min/maxDistance is disparity post-processing and has no effect "
              "on ideal depth; clippingRange is render clipping")
    assert losses == [
        f"conversion-loss: target=isaac status=unsupported field=sensor/front.depth_{field}_m "
        f"value={value} reason={reason}"
        for field, value in [("max", 7.5), ("min", 0.25)]
    ]


@pytest.fixture
def fake_loss_backend(monkeypatch):
    def install(status):
        def write_model(urdf, stage, packages, contact, drives, sensor_list, report):
            (stage / "r.usda").write_bytes(b"staged model\n")
            report.register(kind="joint", name="rj", field="velocity", value=1,
                            status=status, reason="test loss")
            return Path("r.usda")

        monkeypatch.setattr("asset_converter.backends.isaac.model.convert_into", write_model)

    return install


def test_model_reports_loss_and_publishes(urdf, tmp_path, fake_loss_backend, capsys):
    fake_loss_backend("approximated")
    out = tmp_path / "out"
    assert main(["model", str(urdf), "--target", "isaac", "-o", str(out)]) == 0
    captured = capsys.readouterr()
    assert captured.err == (
        "conversion-loss: target=isaac status=approximated "
        "field=joint/rj.velocity value=1 reason=test loss\n"
    )
    assert captured.out == f"{out / 'r.usda'}\n"
    assert list(out.iterdir()) == [out / "r.usda"]
    assert (out / "r.usda").read_bytes() == b"staged model\n"


@pytest.mark.parametrize("status", ["unsupported", "approximated"])
def test_model_strict_loss_discards_stage(urdf, tmp_path, fake_loss_backend,
                                          status, capsys):
    fake_loss_backend(status)
    out = tmp_path / "out"
    rc = main(["model", str(urdf), "--target", "isaac", "--strict", "-o", str(out)])
    assert rc == 1
    captured = capsys.readouterr()
    assert (
        f"conversion-loss: target=isaac status={status} "
        "field=joint/rj.velocity value=1 reason=test loss"
    ) in captured.err.splitlines()
    assert captured.out == ""
    assert list(tmp_path.iterdir()) == [urdf]


def test_strict_loss_raises_convert_error_and_preserves_output(urdf, tmp_path,
                                                               fake_loss_backend):
    fake_loss_backend("unsupported")
    out = tmp_path / "out"
    out.mkdir()
    model = out / "r.usda"
    model.write_bytes(b"original model\n")
    with pytest.raises(ConvertError):
        convert_urdf(urdf, out, strict=True)
    assert set(tmp_path.rglob("*")) == {urdf, out, model}
    assert model.read_bytes() == b"original model\n"


def test_isaac_without_armature_or_depth_range_preserves_usd_bytes(urdf, tmp_path, capsys):
    def convert_and_read(out, *flags):
        rc = main(["model", str(urdf), "--target", "isaac", "-o", str(out), *flags])
        captured = capsys.readouterr()
        assert rc == 0, captured.err
        assert "conversion-loss:" not in captured.err
        assert (out / "r.usda").is_file()
        return {p.relative_to(out): p.read_bytes() for p in out.rglob("*") if p.is_file()}

    # With this URDF's zero gains, an explicit effort drive matches the default drive.
    actuation = tmp_path / "actuation.toml"
    actuation.write_text('schema_version = "1.0"\n[[joint]]\njoint = "rj"\nmode = "effort"\n')
    default = convert_and_read(tmp_path / "default")
    configured = convert_and_read(tmp_path / "strict", "--strict", "--actuation", str(actuation))
    assert configured == default


def test_model_with_actuation_toml(urdf, tmp_path):
    toml = tmp_path / "act.toml"
    toml.write_text(
        'schema_version = "1.0"\n[[joint]]\njoint = "rj"\nmode = "position"\n'
        "kp_Nm_rad = 100\nkd_Nms_rad = 4\n"
    )
    out = tmp_path / "out"
    rc = main(["model", str(urdf), "--target", "isaac", "-o", str(out),
               "--actuation", str(toml)])
    assert rc == 0
    stage = Usd.Stage.Open(str(out / "r.usda"))
    prims = [p for p in stage.Traverse() if p.GetName() == "rj"
             and "PhysicsDriveAPI:angular" in p.GetAppliedSchemas()]
    assert len(prims) == 1
    drive = UsdPhysics.DriveAPI(prims[0], "angular")
    assert drive.GetStiffnessAttr().Get() == pytest.approx(100 * math.pi / 180)
    assert drive.GetDampingAttr().Get() == pytest.approx(4 * math.pi / 180)


def test_model_bad_toml_exit1_no_traceback(urdf, tmp_path, capsys):
    toml = tmp_path / "act.toml"
    toml.write_text("not = [valid")
    out = tmp_path / "out"
    rc = main(["model", str(urdf), "--target", "isaac", "-o", str(out),
               "--actuation", str(toml)])
    err = capsys.readouterr().err
    assert rc == 1
    assert "act.toml" in err
    assert "Traceback" not in err
    assert not out.exists()


def test_model_bad_urdf_exit1(tmp_path, capsys):
    bad = tmp_path / "bad.urdf"
    bad.write_text("<robot")
    out = tmp_path / "out"
    rc = main(["model", str(bad), "--target", "isaac", "-o", str(out)])
    err = capsys.readouterr().err
    assert rc == 1
    assert "Traceback" not in err
    assert not out.exists()


def test_isaac_preflight_reports_all_links_without_positive_mass(tmp_path, capsys, monkeypatch):
    collision = '<collision><geometry><box size="1 1 1"/></geometry></collision>'
    zero_mass = _INERTIAL.replace('value="1"', 'value="0"')
    negative_mass = _INERTIAL.replace('value="1"', 'value="-1"')
    urdf = tmp_path / "r.urdf"
    urdf.write_text(
        '<robot name="r">'
        f'<link name="chassis">{collision}</link>'
        f'<link name="wheel">{collision}{zero_mass}</link>'
        f'<link name="caster">{collision}{negative_mass}</link>'
        '<joint name="j1" type="fixed"><parent link="chassis"/><child link="wheel"/></joint>'
        '<joint name="j2" type="fixed"><parent link="chassis"/><child link="caster"/></joint>'
        '</robot>'
    )

    def unexpected_conversion(*args, **kwargs):
        pytest.fail("Isaac conversion started before invalid link masses were reported")

    monkeypatch.setattr("asset_converter.backends.isaac.model.convert_into", unexpected_conversion)
    out = tmp_path / "out"
    rc = main(["model", str(urdf), "--target", "isaac", "-o", str(out)])
    err = capsys.readouterr().err
    assert rc == 1, err
    for name in ("chassis", "wheel", "caster"):
        assert name in err, err
    assert not out.exists()


def test_model_missing_urdf_exit1(tmp_path, capsys):
    rc = main(["model", str(tmp_path / "nope.urdf"), "--target", "isaac",
               "-o", str(tmp_path / "out")])
    assert rc == 1
    assert "nope.urdf" in capsys.readouterr().err


def test_gazebo_missing_gz_raises_convert_error(urdf, tmp_path, monkeypatch):
    from asset_converter.cli import convert_model

    monkeypatch.setenv("PATH", str(tmp_path))
    with pytest.raises(ConvertError, match=r"\bgz\b"):
        convert_model("gazebo", urdf, tmp_path / "out")


def test_target_required_exit2(urdf, tmp_path):
    assert main(["model", str(urdf), "-o", str(tmp_path / "out")]) == 2


def test_output_required_exit2(urdf):
    assert main(["model", str(urdf), "--target", "isaac"]) == 2


def test_unknown_target_exit2(urdf, tmp_path):
    assert main(["model", str(urdf), "--target", "unknown",
                 "-o", str(tmp_path / "out")]) == 2


def test_no_subcommand_exit2():
    assert main([]) == 2


@pytest.mark.parametrize("bad", ["noequals", "=path", "name="])
def test_package_bad_format_exit2(urdf, tmp_path, bad, capsys):
    out = tmp_path / "out"
    rc = main(["model", str(urdf), "--target", "isaac", "-o", str(out),
               "--package", bad])
    assert rc == 2
    assert "--package" in capsys.readouterr().err
    assert not out.exists()


@pytest.mark.parametrize("target", ["isaac", "gazebo"])
def test_package_repeatable_and_passed(urdf, tmp_path, monkeypatch, target):
    import asset_converter.cli as cli

    seen = {}

    def fake(target, urdf_path, out_dir, packages=None, **kw):
        seen["target"] = target
        seen["packages"] = dict(packages)
        seen.update(kw)
        return out_dir

    monkeypatch.setattr(cli, "convert_model", fake)
    rc = main(["model", str(urdf), "--target", target, "-o", str(tmp_path / "o"),
               "--package", "a=/x/a", "--package", "b=/x/b=c",
               "--sensors", "s.toml", "--contact", "c.toml"])
    assert rc == 0
    assert seen["target"] == target
    assert seen["packages"] == {"a": "/x/a", "b": "/x/b=c"}
    assert seen["sensors"] == "s.toml"
    assert seen["contact"] == "c.toml"
    assert seen["actuation"] is None


def test_python_dash_m_gazebo_missing_gz_exit1(urdf, tmp_path, monkeypatch):
    monkeypatch.setenv("PATH", str(tmp_path))
    r = subprocess.run(
        [sys.executable, "-m", "asset_converter", "model", str(urdf),
         "--target", "gazebo", "-o", str(tmp_path / "o")],
        capture_output=True, text=True,
    )
    assert r.returncode == 1, r.stderr
    assert len(r.stderr.splitlines()) == 1
    assert re.search(r"\bgz\b", r.stderr)
    assert "not implemented" not in r.stderr.lower()
    assert not r.stdout
    assert not (tmp_path / "o").exists()


def test_python_dash_m_isaac_success(urdf, tmp_path):
    out = tmp_path / "o"
    r = subprocess.run(
        [sys.executable, "-m", "asset_converter", "model", str(urdf),
         "--target", "isaac", "-o", str(out)],
        capture_output=True, text=True,
    )
    assert r.returncode == 0, r.stderr
    assert (out / "r.usda").is_file()
    assert str(out / "r.usda") in r.stdout


def test_cli_imports_isaac_schema_provider_before_pxr(urdf, tmp_path, monkeypatch):
    # The image can supply plugin manifests that hide an incorrect import order.
    monkeypatch.delenv("PXR_PLUGINPATH_NAME", raising=False)
    probe = tmp_path / "isaac_import_probe.py"
    probe.write_text(dedent("""\
        import sys
        from asset_converter.cli import main

        class ImportObserver:
            def find_spec(self, fullname, path, target=None):
                if fullname == "pxr":
                    providers = {"urdf_usd_converter", "newton_usd_schemas"}
                    assert providers.intersection(sys.modules), (
                        "Isaac imported pxr before the Newton schema provider")

        assert "pxr" not in sys.modules, "CLI imported pxr before dispatch"
        sys.meta_path.insert(0, ImportObserver())
        raise SystemExit(main())
    """))
    out = tmp_path / "out"
    result = subprocess.run(
        [sys.executable, "-m", probe.stem, "model", str(urdf),
         "--target", "isaac", "-o", str(out)],
        cwd=tmp_path, capture_output=True, text=True,
    )
    assert result.returncode == 0, result.stderr
    assert (out / "r.usda").is_file()


def test_isaac_dispatch_after_usd_stage_creation(urdf, tmp_path):
    out = tmp_path / "out"
    result = subprocess.run(
        [sys.executable, "-c",
         "from pxr import Usd\n"
         "stage = Usd.Stage.CreateInMemory()\n"
         "stage.DefinePrim('/existing', 'Xform')\n"
         "from asset_converter.cli import main\n"
         "raise SystemExit(main())",
         "model", str(urdf), "--target", "isaac", "-o", str(out)],
        capture_output=True, text=True,
    )
    assert result.returncode == 0, result.stderr
    assert (out / "r.usda").is_file()
