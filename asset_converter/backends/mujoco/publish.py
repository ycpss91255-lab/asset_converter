"""Publish immutable meshes before replacing the report and MJCF."""

import os
from functools import partial
from pathlib import Path

from asset_converter.loss_report import REPORT_FILENAME
from asset_converter.publish import publish


def publish_mjcf(stage: Path, out: Path, product: Path):
    publish(stage, out, merge=partial(_merge, filename=product))


def _merge(stage, out, scratch, rollback, *, filename):
    # Install immutable meshes first. Readers of either generation of the
    # XML can open every referenced mesh across the final atomic replace.
    meshes = stage / "meshes"
    if meshes.exists():
        dest = out / "meshes"
        if dest.is_symlink():
            raise ValueError(f"expected a mesh directory at {dest}")
        if not dest.exists():
            dest.mkdir()
            rollback.callback(dest.rmdir)
        for src in meshes.iterdir():
            dst = dest / src.name
            if dst.exists() or dst.is_symlink():
                if dst.is_symlink() or dst.read_bytes() != src.read_bytes():
                    raise ValueError(f"conflicting mesh at {dst}")
            else:
                src.replace(dst)
                rollback.callback(dst.unlink)
    # Keep the previous report available for rollback until the XML is installed.
    report = out / REPORT_FILENAME
    backup = scratch / "previous-report"
    had_report = os.path.lexists(report)
    if had_report:
        os.link(report, backup, follow_symlinks=False)
    (stage / REPORT_FILENAME).replace(report)
    if had_report:
        rollback.callback(backup.replace, report)
    else:
        rollback.callback(report.unlink)
    (stage / filename).replace(out / filename)
