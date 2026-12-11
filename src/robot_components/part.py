"""`PartComponent`: a RobotComponent with a driver inside, the base of every hardware part's component.

    from robot_components import ServoComponent
    from robot_models.interfaces import IdealServo

    servo = ServoComponent(driver=IdealServo("hinge"))
    out = servo.update(set_state=command)        # ServoCommand in
    out.current_state, out.current_config, out.diagnostics, out.status

What a part adds to RobotComponent (robot.py), and nothing else: the driver (`driver=`), checked at activate against
its `typing.Protocol` (`robot_components.driver_protocols`), and RobotComponent's hooks bound to that Protocol's calls
(read_config -> settings, apply_config -> configure, read_status -> status, run_utility -> run, the step -> read).
An actuator's subclass adds `set_state`. Its diagnostics are its Config's `dx` spec (robot_components.diagnostics:
pure data, e.g. ServoDiagnostics), evaluated by one pure function against the state the step saved.

Zach, 2026-12-10: "I am concerned about providing back doors though.. so I think you can then basically like always
hand wire it if you want to. but if you are just within the standard protocl than your good." So the driver is
reached ONLY through its Protocol: no `getattr` fallback onto anything a driver happens to have. A component that
needs more is one you write yourself.
"""

from __future__ import annotations

import dataclasses
from typing import Any

from like_keras.component import Component, path

from robot_components.diagnostics import Finding, PartDiagnostics, evaluate
from robot_components.robot import RobotComponent
from robot_components.driver_protocols import PartDriver, missing_calls


class PartComponent(RobotComponent):
    """A RobotComponent whose state comes from a driver. A subclass names its `protocol`, types its ports, and writes
    `act` (apply a `set_state`), `observe` (one read -> its outputs) and `dx_sources` (what its spec reads); its
    Config's `dx` is the type's diagnostics spec."""

    protocol: type = PartDriver

    @dataclasses.dataclass(frozen=True)
    class Config(RobotComponent.Config):
        dx: PartDiagnostics = PartDiagnostics()  # the part type's diagnostics spec (a subclass names its own)

    @dataclasses.dataclass
    class State(RobotComponent.State):
        reading: Any = None  # this step's reading as observed (None when the read failed or returned nothing)

    def __init__(self, driver: Any = None, config: Any = None, **params: Any) -> None:
        Component.__init__(self, config, **params)
        self.__dict__["driver"] = driver

    def activate(self) -> None:
        driver, name = self.__dict__.get("driver"), type(self).__name__
        if driver is None:
            raise RuntimeError(f"{path(self)} has no driver: build it with {name}(driver=...)")
        missing = missing_calls(driver, self.protocol)
        if missing:
            raise TypeError(f"{name}(driver={type(driver).__name__}): the driver lacks {list(missing)} of "
                            f"{self.protocol.__name__} (robot_components.driver_protocols)")
        super().activate()

    # ------------------------------------------------------------------------------------------ the driver's calls

    def read_config(self) -> Any:
        return self.driver.settings()

    def apply_config(self, changes: Any) -> Any:
        return self.driver.configure(changes)

    def read_status(self) -> str:
        return self.driver.status()

    def run_utility(self, name: str, *, dry_run: bool) -> Any:
        return self.driver.run(name, dry_run=dry_run)

    def diagnostic_path(self) -> str:
        return self.driver.name

    def step(self, inputs: dict[str, Any], publish: set[str], *,
             changed: bool) -> tuple[dict[str, Any], Finding | None, BaseException | None]:
        if self.state.control_enabled:
            self.act(inputs)
        elif inputs.get("set_state") is not None:
            self._refuse("set_state")  # WHY: disabled never commands the driver; the refusal says why
        reading, read_error = self._call("read", self.driver.read, refusal=False)
        values = self.observe(reading, inputs, publish, changed=changed)
        return values, None, read_error

    def diagnose_now(self) -> Finding | None:
        return evaluate(self.config.dx, self.dx_sources())

    def dx_sources(self) -> dict[str, Any]:
        """What the spec's variables read, from the state the step saved (a servo: reading, settings, unchanged_steps)."""
        return {"reading": self.state.reading, "settings": self.state.current_config,
                "unchanged_steps": self.state.unchanged_steps}

    # ------------------------------------------------------------------------------------------ per part type

    def act(self, inputs: dict[str, Any]) -> None:
        """Apply this step's `set_state` (an actuator overrides it); a sensor has none."""

    def observe(self, reading: Any, inputs: dict[str, Any], publish: set[str], *, changed: bool) -> dict[str, Any]:
        """One read -> the type's outputs ({port: value}, `current_state` among them); saves what `dx_sources` reads.
        Cheap: the diagnostics evaluate on their own cadence."""
        raise NotImplementedError(f"{type(self).__name__}.observe")

    def __repr__(self) -> str:
        return f"{type(self).__name__}({path(self)!r}, driver={self.__dict__.get('driver')!r})"


__all__ = ["PartComponent"]
