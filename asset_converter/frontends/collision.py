"""Parse contact.toml collision tables and resolve them against URDF names."""

import xml.etree.ElementTree as ET
from dataclasses import dataclass, field

from asset_converter.ir.collision import Approximation, Collision


def _table(value, where, errors, keys=None):
    if not isinstance(value, dict):
        errors.append(f"{where}: must be a table")
        return {}
    if keys is not None:
        for key in sorted(value.keys() - keys):
            errors.append(f"{where}.{key}: unknown field")
    return value


def _value(table, where, errors):
    try:
        return Approximation(table.get("approximation"))
    except ValueError:
        errors.append(f"{where}.approximation: expected convex_hull, convex_decomposition "
                      f"or none, got {table.get('approximation')!r}")
        return None


@dataclass
class CollisionRules:
    default: Approximation | None = None
    links: dict[str, Approximation | None] = field(default_factory=dict)
    collisions: dict[tuple[str, str], Approximation] = field(default_factory=dict)

    def resolve(self, robot: ET.Element, errors: list[str]) -> dict[str, list[Collision]]:
        result = {}
        for link in robot.findall("link"):
            name = link.get("name")
            inherited = self.links.get(name) or self.default
            result[name] = []
            for index, element in enumerate(link.findall("collision")):
                mesh = element.find("geometry/mesh")
                collider = element.get("name")
                result[name].append(Collision(
                    name, collider, index, mesh.get("filename") if mesh is not None else None,
                    self.collisions.get((name, collider), inherited),
                ))

        for name in sorted(self.links.keys() - result.keys()):
            errors.append(f"collision.link.{name}: unknown URDF link")
        for link, name in self.collisions:
            if link in result and sum(c.name == name for c in result[link]) != 1:
                errors.append(f"collision.link.{link}.collision.{name}: "
                              "expected one named URDF collision on this link")
        return result


def parse_collision_rules(data, errors: list[str]) -> CollisionRules:
    rules = CollisionRules()
    root = _table(data, "collision", errors, {"default", "link"})
    if "default" in root:
        table = _table(root["default"], "collision.default", errors, {"approximation"})
        rules.default = _value(table, "collision.default", errors)
    for link, entry in _table(root.get("link", {}), "collision.link", errors).items():
        where = f"collision.link.{link}"
        table = _table(entry, where, errors, {"approximation", "collision"})
        rules.links[link] = (_value(table, where, errors)
                             if "approximation" in table or "collision" not in table else None)
        named = _table(table.get("collision", {}), f"{where}.collision", errors)
        for name, entry in named.items():
            path = f"{where}.collision.{name}"
            value = _value(_table(entry, path, errors, {"approximation"}), path, errors)
            if value is not None:
                rules.collisions[link, name] = value
    return rules
