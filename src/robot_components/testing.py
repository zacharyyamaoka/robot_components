"""Run like_keras's config conformance kit on a robot component in one call (like_keras CONTRACT §15 A97).

    from robot_components.testing import config_conformance

    def test_config():
        config_conformance(lambda: rc.component(MySimDriver("front"))).check()

`config_conformance(factory)` builds `like_keras.testing.ConfigConformance` with a sample for every Config field from
`sample_for`, which changes a value without breaking the component: a number grows, a string gains a suffix, a
utilities table gains a row, a diagnostics spec changes its first float threshold. A driver repo's whole test file is
the docs page how-to/prove-a-driver-s-config.md. Pass `samples=` to replace any of them.
"""

from __future__ import annotations

import dataclasses
from collections.abc import Callable
from typing import Any


def sample_for(value: Any) -> Any:
    """A value of the same kind as `value` that differs from it and keeps the component working; TypeError when there
    is no such rule (then pass that field's sample yourself)."""
    if isinstance(value, bool):
        return not value
    if isinstance(value, float):
        return value * 1.5 + 0.25
    if isinstance(value, int):
        return value + 1
    if isinstance(value, str):
        return f"{value}_conformance"
    if isinstance(value, tuple):  # a utilities table: one more (name, title, summary, side_effect) row
        return (*value, ("conformance", "Conformance", "added by the kit's sample", "none"))
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        for field in dataclasses.fields(value):
            inner = getattr(value, field.name)
            if isinstance(inner, float):
                return dataclasses.replace(value, **{field.name: sample_for(inner)})
        for field in dataclasses.fields(value):
            inner = getattr(value, field.name)
            if dataclasses.is_dataclass(inner) and not isinstance(inner, type):
                changed = sample_for(inner)
                if changed != inner:
                    return dataclasses.replace(value, **{field.name: changed})
        return value
    raise TypeError(f"no sample rule for {value!r}: pass samples={{field: value}}")


def config_samples(component: Any) -> dict[str, Any]:
    """{field: sample_for(its value)} for every field of `component`'s Config."""
    return {field.name: sample_for(getattr(component.config, field.name))
            for field in dataclasses.fields(component.config)}


def config_conformance(factory: Callable[[], Any], *, samples: dict[str, Any] | None = None, **options: Any) -> Any:
    """`like_keras.testing.ConfigConformance` over `factory()`, its samples from `config_samples` (yours win).
    `options` go to the kit (hz, hold_s, wire, invalid, timeout_s)."""
    from like_keras.testing import ConfigConformance

    return ConfigConformance(factory, {**config_samples(factory()), **(samples or {})}, **options)


__all__ = ["config_conformance", "config_samples", "sample_for"]
