"""Publish staged output under a directory lock, with rollback on failure."""

import errno
import fcntl
import os
import shutil
import tempfile
from contextlib import ExitStack
from pathlib import Path

from asset_converter.loss_report import REPORT_FILENAME, LossReport


def _replace(src, dst):
    try:
        src.replace(dst)
    except OSError as exc:
        if exc.errno != errno.EXDEV:
            raise
        # A mount point inside out needs a same-filesystem rename. Copy the
        # file beside its destination; keep the rollback tree outside out.
        fd, name = tempfile.mkstemp(dir=dst.parent)
        os.close(fd)
        local = Path(name)
        try:
            if src.is_symlink():
                local.unlink()
            shutil.copy2(src, local, follow_symlinks=False)
            local.replace(dst)
        finally:
            local.unlink(missing_ok=True)


def _merge_tree(stage, out, scratch, rollback):
    for src in sorted(stage.rglob("*")):
        dst = out / src.relative_to(stage)
        if src.is_dir():
            if not dst.is_dir():
                dst.mkdir()
                rollback.callback(dst.rmdir)
            continue
        if dst.is_dir():
            raise IsADirectoryError(f"expected a file at {dst}")
        if not os.path.lexists(dst):
            rollback.callback(dst.unlink, missing_ok=True)
            shutil.move(src, dst)
            continue

        backup = scratch / src.relative_to(stage)
        backup.parent.mkdir(parents=True, exist_ok=True)
        try:
            os.link(dst, backup, follow_symlinks=False)
        except OSError:
            shutil.copy2(dst, backup, follow_symlinks=False)
        # Register before the rename: a signal can arrive just after it.
        rollback.callback(_replace, backup, dst)
        _replace(src, dst)


def publish(stage: Path, out: Path, *, merge=_merge_tree, report: LossReport | None = None) -> None:
    """Install a new tree or merge a finished generation into existing output."""
    with ExitStack() as cleanup:
        parent = os.open(out.parent, os.O_RDONLY | os.O_DIRECTORY)
        cleanup.callback(os.close, parent)
        fcntl.flock(parent, fcntl.LOCK_EX)
        # Refresh an existing report under the lock so a later conversion clears old skips.
        if report is not None and (report.skip_unit_check or (out / REPORT_FILENAME).is_file()):
            report.write_json(stage / REPORT_FILENAME)
        if not out.exists():
            stage.replace(out)
            return
        scratch = Path(cleanup.enter_context(tempfile.TemporaryDirectory(dir=stage.parent)))
        with ExitStack() as rollback:
            merge(stage, out, scratch, rollback)
            rollback.pop_all()
