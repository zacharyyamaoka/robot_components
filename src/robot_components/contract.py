"""The component contract as data: every stock class's ports and config fields, hashed, so a dependent can pin to it.

    from robot_components import contract
    contract.load()                 # the shipped contract.json: {"components": {...}, "contract_hash": "sha256:..."}
    contract.build()                # the same, read from the live classes (tools/contract.py check compares the two)
    contract.diff(old, new)         # [Change("breaking", "ServoComponent: port status removed"), ...]

WHY (versioning/1 §10, Zach 2026-12-12: "sometimes we are backward compatible but sometimes ... a major revision ... my
goal is to have a stable release of [robot_component_viz] soon"): robot_component_viz draws a layout from these ports,
so it stamps each layout with `contract_hash` and can tell which layouts a new robot_components moved. The ports are
read the way like_keras writes them into `deployment.describe()` (`dir`, `type`, `monitor`), so a datasheet row and a
contract row compare field for field. `api.py` is the hand-written ruler for names and types; this file is the
generated record of the whole class, config included, that tools compare across versions.
"""

from __future__ import annotations

import dataclasses
import hashlib
import json
import pathlib
from typing import Any

SCHEMA = "robot-components-contract/1"
PATH = pathlib.Path(__file__).with_name("contract.json")


@dataclasses.dataclass(frozen=True)
class Change:
    """One difference between two contracts: `kind` is "breaking" or "added" (versioning/1 §2)."""

    kind: str
    text: str

    def __str__(self) -> str:
        return f"{self.kind}: {self.text}"


def _class(name: str) -> type:
    import robot_components as rc

    if hasattr(rc, name):
        return getattr(rc, name)
    from robot_components import hardware_interface

    return getattr(hardware_interface, name)


def _annotation(kind: Any) -> str:
    if isinstance(kind, str):
        return kind
    return getattr(kind, "__qualname__", None) if isinstance(kind, type) else str(kind)


def describe_class(cls: type) -> dict[str, Any]:
    """One class's row: its ports as describe() spells them (dir, type, monitor) and its Config's fields (name: type)."""
    from like_keras.component import In, Out, type_name

    ports: dict[str, dict[str, Any]] = {}
    for klass in reversed(cls.__mro__):
        for name, value in vars(klass).items():
            if isinstance(value, (In, Out)):
                ports[name] = {"dir": "out" if value.output else "in", "type": type_name(value.type),
                               "monitor": bool(getattr(value, "monitor", False))}
    config = getattr(cls, "Config", None)
    fields = ({f.name: _annotation(f.type) for f in dataclasses.fields(config)}
              if dataclasses.is_dataclass(config) else {})
    return {"impl": f"{cls.__module__}:{cls.__qualname__}", "ports": dict(sorted(ports.items())),
            "config": dict(sorted(fields.items()))}


def contract_hash(components: dict[str, Any]) -> str:
    """sha256 of the canonical JSON of `components` (sorted keys, no spaces): the same classes, the same hash."""
    text = json.dumps(components, sort_keys=True, separators=(",", ":"))
    return "sha256:" + hashlib.sha256(text.encode()).hexdigest()


def build() -> dict[str, Any]:
    """The contract read from the live stock classes (every class in `api.COMPONENTS`)."""
    from robot_components import api

    components = {name: describe_class(_class(name)) for name in sorted(api.COMPONENTS)}
    return {"schema": SCHEMA, "components": components, "contract_hash": contract_hash(components)}


def dumps(document: dict[str, Any]) -> str:
    """contract.json's text: indented, sorted, newline-terminated (diffs read port by port)."""
    return json.dumps(document, indent=1, sort_keys=True) + "\n"


def load(path: str | pathlib.Path = PATH) -> dict[str, Any]:
    """The committed contract (shipped in the wheel beside this module)."""
    return json.loads(pathlib.Path(path).read_text(encoding="utf-8"))


def _spelled(value: Any) -> str:
    """A port as `out control/ServoState` (+ ` monitor`), a config field as its type."""
    if isinstance(value, dict):
        return f"{value.get('dir')} {value.get('type')}" + (" monitor" if value.get("monitor") else "")
    return str(value)


def diff(old: dict[str, Any], new: dict[str, Any]) -> list[Change]:
    """What changed from `old` to `new`: a removed, renamed (= removed + added) or retyped port or config field, or a
    removed class, is breaking; a new class, port or field is added. Breaking first, then added."""
    changes: list[Change] = []
    old_c, new_c = old.get("components", {}), new.get("components", {})
    for name in sorted(set(old_c) - set(new_c)):
        changes.append(Change("breaking", f"{name}: class removed"))
    for name in sorted(set(new_c) - set(old_c)):
        changes.append(Change("added", f"{name}: new class"))
    for name in sorted(set(old_c) & set(new_c)):
        for section, noun in (("ports", "port"), ("config", "config field")):
            before, after = old_c[name].get(section, {}), new_c[name].get(section, {})
            for key in sorted(set(before) - set(after)):
                changes.append(Change("breaking", f"{name}: {noun} {key} removed"))
            for key in sorted(set(after) - set(before)):
                changes.append(Change("added", f"{name}: new {noun} {key}"))
            for key in sorted(set(before) & set(after)):
                if before[key] != after[key]:
                    changes.append(Change("breaking", f"{name}: {noun} {key} changed {_spelled(before[key])} -> "
                                                      f"{_spelled(after[key])}"))
    return sorted(changes, key=lambda change: change.kind != "breaking")


__all__ = ["Change", "PATH", "SCHEMA", "build", "contract_hash", "describe_class", "diff", "dumps", "load"]
