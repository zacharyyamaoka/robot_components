"""`PartComponent`: a RobotComponent with a driver inside, the base of every hardware part's component.

    from robot_components import ServoComponent
    from robot_models.interfaces import IdealServo

    servo = ServoComponent(driver=IdealServo("hinge"))
    out = servo.update(set_state=command)        # ServoCommand in
    out.current_state, out.current_config, out.diagnostics, out.lifecycle, out.mode, out.activity

What a part adds to RobotComponent (robot.py), and nothing else: the driver (`driver=`), checked at activate against
its `typing.Protocol` (`robot_components.driver_protocols`), and RobotComponent's hooks bound to that Protocol's calls
(read_config -> settings, apply_config -> configure, read_status -> status, run_utility -> run, the step -> read).
WHY the driver calls keep the names `settings()` / `configure()` while everything else says config (robot_msgs 0.37):
every driver repo implements them; renaming the Protocol is its own sweep (docs/peps/0006, follow-up).
An actuator's subclass adds `set_state`. Its diagnostics are its Config's `dx` spec (robot_diagnostics' pure data, e.g.
ServoDiagnostics): every read is folded into `state.dx_state` by `observe`, and on the dx tick `diagnose` judges it
and the rollup is published (robot_diagnostics PEP 0002's standard wiring).

Zach, 2026-12-10: "I am concerned about providing back doors though.. so I think you can then basically like always
hand wire it if you want to. but if you are just within the standard protocl than your good." So the driver is
reached ONLY through its Protocol: no `getattr` fallback onto anything a driver happens to have. A component that
needs more is one you write yourself.
"""

from __future__ import annotations

import dataclasses
from typing import Any

from like_keras.component import Component, path
from like_keras.config import live

from robot_components import diagnostics as dx
from robot_components.driver_protocols import PartDriver, missing_calls
from robot_components.robot import Finding, RobotComponent


class PartComponent(RobotComponent):
    """A RobotComponent whose state comes from a driver. A subclass names its `protocol`, types its ports, and writes
    `act` (apply a `set_state`) and `observe` (one read -> its outputs); its Config's `dx` is the type's diagnostics
    spec, and `dx_reading` / `dx_spec` say what the spec reads and which spec judges it."""

    protocol: type = PartDriver

    @dataclasses.dataclass(frozen=True)
    class Config(RobotComponent.Config):
        # live: read by reference every step; `reconfigure` starts its dx_state over (it was folded under the old spec)
        dx: dx.Diagnostics = live(dx.Diagnostics())  # the part type's diagnostics spec (a subclass names its own)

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

    def reconfigure(self, old: Any, new: Any, changed: frozenset[str]) -> None:
        """like_keras A80's hook, after a live Config change lands: a new `dx` spec starts its dx_state over (what was
        folded in was folded under the old spec's tasks and windows)."""
        if "dx" in changed:
            self.state.dx_state = None

    # ------------------------------------------------------------------------------------------ the driver's calls

    def read_config(self) -> Any:
        return self.driver.settings()

    def apply_config(self, changes: Any) -> Any:
        return self.driver.configure(changes)

    def read_status(self) -> str:
        return self.driver.status()

    # WHY these restart by default (docs/peps/0006): a stream's rate or whether it runs at all is chosen when the stream
    # starts on every camera SDK we use (librealsense rs.config, V4L2 S_FMT, GenICam AcquisitionStart), so changing one
    # restarts that driver's stream; every other field a driver takes in `configure` is applied while it runs.
    RESTART_FIELDS = frozenset({"frame_rate", "color_enabled", "depth_enabled"})

    def default_tier(self, name: str) -> str:
        """A part's field tier when its driver declares none (its config's header.meta["apply"]): restart for the stream
        fields (`RESTART_FIELDS`), else live."""
        return "restart" if name in self.RESTART_FIELDS else "live"

    def _tiered(self, name: str, value: Any) -> bool:
        """A part's tiers name the fields its driver supports: those that read back as a value (None = unsupported)."""
        return value is not None

    def field_problem(self, name: str, value: Any, current: Any, tier: str | None) -> str:
        """RobotComponent's check, plus: a field the driver reads back as None is one it does not support."""
        if current is None and tier is None:
            return f"{self.diagnostic_path()} does not support {name} (it reads back as None)"
        return super().field_problem(name, value, current, tier)

    def run_utility(self, name: str, *, dry_run: bool) -> Any:
        return self.driver.run(name, dry_run=dry_run)

    def utility_rows(self) -> tuple[tuple[str, str, str, str], ...]:
        """The driver's live `utilities()` (its Protocol's call, no back door), read when asked (a DESCRIBE), so an
        owner's sheet says what this driver offers now (moteus real drops `identify`). WHY a fallback, not a raise: a
        driver that cannot answer must not break the sheet; it then shows what its Config declares."""
        driver = self.__dict__.get("driver")
        if driver is not None:
            try:
                return tuple((u.name, u.title, u.summary, u.side_effect) for u in driver.utilities())
            except Exception:
                pass
        return super().utility_rows()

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
        # WHY every read, a failed one too (None): observe is the cheap aggregation; a read that returned nothing ages
        # the heartbeat, so a part that stops answering is diagnosed from its own dx_state.
        spec = self.dx_spec()
        self.state.dx_state = dx.observe(spec, self.state.dx_state or dx.initial_state(spec),
                                         self.dx_reading(reading), self.dx_clock())
        return values, None, read_error

    def diagnose_now(self, now: float) -> Any:
        spec = self.dx_spec()
        records = dx.diagnose(spec, self.state.dx_state or dx.initial_state(spec), now, path=self.diagnostic_path(),
                              expected_period_s=self._expected_period(), uptime_s=self._uptime())
        return records[0]  # the rollup; its code names the worst task's cause

    def dx_spec(self) -> dx.Diagnostics:
        """The spec that judges this part: its Config's `dx` (a servo fills in its caps from its settings)."""
        return self.config.dx

    def dx_reading(self, reading: Any) -> Any:
        """What the spec reads from one read: the reading itself (a colour camera: the colour Image of an RGBD frame)."""
        return reading

    # ------------------------------------------------------------------------------------------ per part type

    def act(self, inputs: dict[str, Any]) -> None:
        """Apply this step's `set_state` (an actuator overrides it); a sensor has none."""

    def observe(self, reading: Any, inputs: dict[str, Any], publish: set[str], *, changed: bool) -> dict[str, Any]:
        """One read -> the type's outputs ({port: value}, `current_state` among them). Cheap: the diagnostics fold the
        reading in after it and judge on their own cadence."""
        raise NotImplementedError(f"{type(self).__name__}.observe")

    def __repr__(self) -> str:
        return f"{type(self).__name__}({path(self)!r}, driver={self.__dict__.get('driver')!r})"


__all__ = ["PartComponent"]
