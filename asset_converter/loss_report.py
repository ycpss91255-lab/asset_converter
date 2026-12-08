"""Conversion losses registered by a backend during one model conversion."""

import json
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Literal


@dataclass(frozen=True, order=True)
class _Loss:
    # Sort by name and field first, including when multiple kinds share a name.
    name: str
    field: str
    kind: Literal["joint", "sensor", "collision"]
    status: Literal["unsupported", "approximated"]
    value: str
    reason: str


class LossReport:
    def __init__(self, target: str):
        self.target = target
        self._losses: list[_Loss] = []

    def register(
        self, *, kind: Literal["joint", "sensor", "collision"], name: str, field: str,
        value: object, status: Literal["unsupported", "approximated"], reason: str,
    ) -> None:
        self._losses.append(_Loss(name, field, kind, status, str(value), reason))

    def write_json(self, path: Path) -> None:
        entries = [asdict(loss) for loss in sorted(self._losses)]
        data = {"target": self.target, "entries": entries}
        path.write_text(json.dumps(data, sort_keys=True, indent=2) + "\n", encoding="utf-8")

    def emit(self) -> int:
        """Write one line per loss to stderr and return the number reported."""
        for loss in sorted(self._losses):
            print(
                f"conversion-loss: target={self.target} status={loss.status} "
                f"field={loss.kind}/{loss.name}.{loss.field} "
                f"value={loss.value} reason={loss.reason}",
                file=sys.stderr,
            )
        return len(self._losses)
