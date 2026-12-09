"""Rollback for an output mounted on a different filesystem from staging."""

import errno
import os
from pathlib import Path

import pytest

from asset_converter.publish import publish


def test_cross_device_replacement_restores_files_and_symlinks(tmp_path, monkeypatch):
    stage = tmp_path / "stage"
    out = tmp_path / "out"
    stage.mkdir()
    out.mkdir()
    (out / "a").write_bytes(b"previous")
    (out / "b").symlink_to("a")
    (out / "z").mkdir()  # Fail after both replacements.
    for name in ("a", "b", "z"):
        (stage / name).write_bytes(b"incoming")

    replace = Path.replace
    mkdir = os.mkdir

    def output_mkdir(path, *args, **kwargs):
        assert not Path(path).is_relative_to(out), f"unexpected backup directory: {path}"
        return mkdir(path, *args, **kwargs)

    def mounted_link(src, dst, **kwargs):
        assert Path(src).is_relative_to(out) and not Path(dst).is_relative_to(out)
        raise OSError(errno.EXDEV, "different filesystems")

    def mounted_replace(src, dst):
        if src.is_relative_to(out) != dst.is_relative_to(out):
            raise OSError(errno.EXDEV, "different filesystems")
        return replace(src, dst)

    monkeypatch.setattr(os, "mkdir", output_mkdir)
    monkeypatch.setattr(os, "link", mounted_link)
    monkeypatch.setattr(Path, "replace", mounted_replace)
    with pytest.raises(IsADirectoryError, match="expected a file"):
        publish(stage, out)
    assert (out / "a").read_bytes() == b"previous"
    assert (out / "b").readlink() == Path("a")
    assert sorted(p.name for p in out.iterdir()) == ["a", "b", "z"]
