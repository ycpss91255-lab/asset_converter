"""Conversion losses registered by a backend during one model conversion."""

import json
import sys
from dataclasses import asdict, dataclass, replace
from pathlib import Path
from typing import Literal


REPORT_FILENAME = "conversion_report.json"

_Kind = Literal["joint", "sensor", "collision", "light"]


@dataclass(frozen=True, order=True)
class _Loss:
    # Sort by name and field first, including when multiple kinds share a name.
    name: str
    field: str
    kind: _Kind
    status: Literal["unsupported", "approximated"]
    value: str
    reason: str


class LossReport:
    def __init__(self, target: str, *, skip_unit_check: bool = False):
        self.target = target
        self.skip_unit_check = skip_unit_check
        self._losses: list[_Loss] = []

    def register(
        self, *, kind: _Kind, name: str, field: str,
        value: object, status: Literal["unsupported", "approximated"], reason: str,
    ) -> None:
        self._losses.append(_Loss(name, field, kind, status, str(value), reason))

    def include(self, report: "LossReport", *, prefix: str) -> None:
        """Include a model instance's losses using its attached MJCF names."""
        self._losses.extend(replace(loss, name=prefix + loss.name) for loss in report._losses)

    def write_json(self, path: Path) -> None:
        entries = [asdict(loss) for loss in sorted(self._losses)]
        data = {"target": self.target, "entries": entries}
        if self.skip_unit_check:
            data["skipped_checks"] = ["unit"]
        path.write_text(json.dumps(data, sort_keys=True, indent=2) + "\n", encoding="utf-8")

    def emit(self) -> int:
        """Write one line per loss to stderr and return the number reported."""
        if self.skip_unit_check:
            print(f"preflight: target={self.target} unit check skipped (--skip-unit-check)",
                  file=sys.stderr)
        for loss in sorted(self._losses):
            print(
                f"conversion-loss: target={self.target} status={loss.status} "
                f"field={loss.kind}/{loss.name}.{loss.field} "
                f"value={loss.value} reason={loss.reason}",
                file=sys.stderr,
            )
        return len(self._losses)
