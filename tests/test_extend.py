"""Acceptance: extend the registry from outside the package (docs/how-to/write-your-own-component.md is run, not trusted).

Frozen before the implementation (2026-12-11); the implementer does not edit it.

Zach, 2026-12-11: "robot components will kind of be our top level thing ... it will basically become our registry with
all of our components in here ... if you want to extend it, you should just ... import the base component and then you
can implement it yourself".

- `robot_components.register(key, cls, settings_type=..., kind=...)` adds a component class for a part type; afterwards
  `component(driver)` finds it by the driver's settings type (and kind), with no robot_models Contract.
- `missing_calls` works on a Protocol defined outside driver_protocols.py (a subclass of PartDriver).
- The how-to's code block runs and prints exactly the output the page shows.
- Registering over a built-in key is refused (the stock table is the stock table).
"""

from __future__ import annotations

import io
import re
from contextlib import redirect_stdout
from pathlib import Path

import pytest

HOW_TO = Path(__file__).resolve().parents[1] / "docs" / "how-to" / "write-your-own-component.md"


def _blocks(kind: str) -> list[str]:
    return re.findall(rf"```{kind}\n(.*?)```", HOW_TO.read_text(encoding="utf-8"), re.S)


def test_the_how_to_runs_and_prints_what_it_shows():
    from robot_components import registry

    before = dict(registry.REGISTERED)
    try:
        (code,) = _blocks("python")
        (shown,) = _blocks("text")
        printed = io.StringIO()
        with redirect_stdout(printed):
            # WHY dont_inherit: this file's `from __future__ import annotations` must not leak into the page's code
            exec(compile(code, str(HOW_TO), "exec", dont_inherit=True), {"__name__": "how_to"})
        assert printed.getvalue().strip() == shown.strip()
    finally:
        registry.REGISTERED.clear()
        registry.REGISTERED.update(before)


def test_register_refuses_a_built_in_key():
    import robot_components as rc

    with pytest.raises(ValueError, match="servo"):
        rc.register("servo", rc.ServoComponent)


def test_missing_calls_reads_a_protocol_defined_elsewhere():
    from typing import Protocol, runtime_checkable

    from robot_components.driver_protocols import PartDriver, missing_calls

    @runtime_checkable
    class ThingDriver(PartDriver, Protocol):
        def poke(self) -> None: ...

    class Thing:
        name = "thing"

        def status(self): ...
        def settings(self): ...
        def configure(self, changes): ...
        def utilities(self): ...
        def run(self, name, *, dry_run=False): ...

    assert missing_calls(Thing(), ThingDriver) == ("poke",)
