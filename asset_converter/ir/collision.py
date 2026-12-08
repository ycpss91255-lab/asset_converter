"""Mesh collision intent, independent of the target simulator."""

from dataclasses import dataclass
from enum import StrEnum


class Approximation(StrEnum):
    HULL = "convex_hull"
    DECOMPOSITION = "convex_decomposition"
    NONE = "none"


@dataclass(frozen=True)
class Collision:
    link: str
    name: str | None
    index: int
    mesh: str | None
    requested: Approximation | None

    @property
    def approximation(self) -> Approximation:
        return self.requested or Approximation.HULL

    @property
    def label(self) -> str:
        return f"{self.link}/{self.name or f'[{self.index}]'}"
