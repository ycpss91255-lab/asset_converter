"""Conversion losses registered by a backend during one model conversion."""

import sys
from dataclasses import dataclass
from typing import Literal


@dataclass(frozen=True, order=True)
class _Loss:
    # Sort by name and field first, including when multiple kinds share a name.
    name: str
    field: str
    kind: Literal["joint", "sensor"]
    status: Literal["unsupported", "approximated"]
    value: str
    reason: str


class LossReport:
    def __init__(self, target: str):
        self.target = target
        self._losses: list[_Loss] = []

    def register(
        self, *, kind: Literal["joint", "sensor"], name: str, field: str,
        value: object, status: Literal["unsupported", "approximated"], reason: str,
    ) -> None:
        self._losses.append(_Loss(name, field, kind, status, str(value), reason))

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
