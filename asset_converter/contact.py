"""Per-link contact friction from ``config/contact.toml`` (asset_converter#78).

Format (decided in sim_asset#100)::

    schema_version = "1.0"

    [[link]]
    link = "wheel_left_link"   # URDF link name, at most once, not "world"
    friction = 0.9             # required, finite, >= 0

    [link.extras]              # optional, not checked
"""

from __future__ import annotations

import math
import tomllib
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Mapping

from asset_converter.frontends.collision import CollisionRules, parse_collision_rules
from asset_converter.ir.collision import Collision

SCHEMA_VERSION = "1.0"
DEFAULT_FRICTION = 1.0
WORLD_LINK = "world"
MATERIALS_SCOPE = "PhysicsMaterials"
PHYSICS_PURPOSE = "physics"  # material:binding:physics

_TOP_KEYS = {"schema_version", "link", "collision"}
_LINK_KEYS = {"link", "friction", "extras"}


class ContactError(ValueError):
    """Invalid contact.toml or contact/model mismatch (all problems listed)."""


def _parse(path: str | Path) -> tuple[dict[str, float], list[str], dict[str, int], CollisionRules]:
    errors: list[str] = []
    try:
        with open(path, "rb") as f:
            data = tomllib.load(f)
    except OSError as e:
        raise ContactError(f"cannot read {path}: {e}") from e
    except tomllib.TOMLDecodeError as e:
        raise ContactError(f"{path}: invalid TOML: {e}") from e

    if "schema_version" not in data:
        errors.append("schema_version: missing")
    elif data["schema_version"] != SCHEMA_VERSION:
        errors.append(
            f"schema_version: must be {SCHEMA_VERSION!r}, "
            f"got {data['schema_version']!r}"
        )
    for key in sorted(set(data) - _TOP_KEYS):
        errors.append(f"{key}: unknown field")

    rules = parse_collision_rules(data.get("collision", {}), errors)
    links = data.get("link", [])
    entries: dict[str, float] = {}
    index: dict[str, int] = {}  # link name -> its [[link]] position
    seen: set[str] = set()
    if not isinstance(links, list) or not all(isinstance(x, dict) for x in links):
        errors.append("link: must be an array of tables ([[link]])")
        return entries, errors, index, rules

    for i, entry in enumerate(links):
        where = f"link[{i}]"
        for key in sorted(set(entry) - _LINK_KEYS):
            errors.append(f"{where}.{key}: unknown field")
        if "extras" in entry and not isinstance(entry["extras"], dict):
            errors.append(f"{where}.extras: must be a table")

        name = entry.get("link")
        if "link" not in entry:
            errors.append(f"{where}.link: missing")
            name = None
        elif not isinstance(name, str) or not name:
            errors.append(f"{where}.link: must be a non-empty string")
            name = None
        elif name == WORLD_LINK:
            errors.append(f"{where}.link: must not be {WORLD_LINK!r}")
            name = None
        elif name in seen:
            errors.append(f"{where}.link: duplicate link {name!r}")
            name = None
        else:
            seen.add(name)
            index[name] = i

        value = entry.get("friction")
        if "friction" not in entry:
            errors.append(f"{where}.friction: missing")
        elif isinstance(value, bool) or not isinstance(value, (int, float)):
            errors.append(f"{where}.friction: must be a number, got {value!r}")
        elif not math.isfinite(value) or value < 0:
            errors.append(f"{where}.friction: must be finite and >= 0, got {value!r}")
        elif name is not None:
            entries[name] = float(value)
    return entries, errors, index, rules


def load_contact(path: str | Path, *, urdf: str | Path | None = None) -> dict[str, float]:
    """Parse and validate contact.toml -> {link name: friction}.

    If a URDF is supplied, each listed link must own a collision in it.
    Raises ContactError listing every problem, each naming its field.
    """
    if urdf is not None:
        return load_model_contact(path, urdf).friction
    entries, errors, _, _ = _parse(path)
    if errors:
        raise ContactError(_format(path, errors))
    return entries


@dataclass
class ModelContact:
    friction: dict[str, float]
    collisions: dict[str, list[Collision]]


def load_model_contact(contact, urdf: ET.Element | str | Path) -> ModelContact:
    """Resolve friction and collision options against the original link hierarchy."""
    if isinstance(contact, ModelContact):
        return contact
    robot = urdf if isinstance(urdf, ET.Element) else ET.parse(urdf).getroot()
    if contact is None or isinstance(contact, Mapping):
        friction, errors, index, rules = dict(contact or {}), [], {}, CollisionRules()
    else:
        friction, errors, index, rules = _parse(contact)
    if errors:
        raise ContactError(_format(contact, errors))
    collisions = rules.resolve(robot, errors)
    errors.extend(_link_errors(
        friction, index, robot.get("name"), set(collisions),
        {name for name, shapes in collisions.items() if shapes},
    ))
    if errors:
        raise ContactError(_format(contact, errors))
    return ModelContact(friction, collisions)


def _format(path: object, errors: list[str]) -> str:
    return f"{path}: {len(errors)} error(s):\n  " + "\n  ".join(errors)


def _link_errors(overrides, index, model_path, links, with_collision) -> list[str]:
    errors = []
    for name in sorted(set(overrides) - links):
        errors.append(f"link {name!r}: no such link in {model_path}")
    for name in sorted((set(overrides) & links) - with_collision):
        where = f"link[{index[name]}].link" if name in index else "link"
        errors.append(
            f"{where}: link {name!r} has no collision, "
            "friction has nowhere to be written"
        )
    return errors


def apply_contact(
    usd_path: str | Path,
    contact: str | Path | Mapping[str, float] | None = None,
) -> dict[str, float]:
    """Bind friction materials to every link's collision, save edited layers.

    ``contact`` is a contact.toml path, an already loaded {link: friction}
    mapping, or None (everything 1.0). Returns {URDF link name: friction}
    for every link that has a collision.
    """
    from asset_converter.contact_usd import apply_contact as apply_usd_contact

    return apply_usd_contact(usd_path, contact)
