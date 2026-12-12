"""`ServoComponent`: one servo on the standard part ports, any `ServoDriver` inside.

    from robot_components import ServoComponent
    from robot_models.interfaces import GenericServo

    servo = ServoComponent(driver=GenericServo("hinge"))     # or driver_moteus' MoteusServoPart: the same class
    out = servo.update(set_state=ServoCommand(name=("hinge",), position=np.array([0.05])))
    out.current_state, out.current_config, out.diagnostics

`set_state` is latest (the newest command is applied every step, as a bus stream is); `set_config` and `request` are
applied once. The diagnostics come from the driver's state alone: robot_diagnostics' `ServoDiagnostics` (pure data),
its effort and velocity caps filled from the settings that read back (`with_settings`); a script calls the same
`observe` / `diagnose`.
"""

from __future__ import annotations

import dataclasses
from typing import Any

from like_keras.component import In, Out
from like_keras.config import live

from robot_components.diagnostics import ServoDiagnostics
from robot_components.driver_protocols import ServoDriver
from robot_components.part import PartComponent


class ServoComponent(PartComponent):
    """One servo on ports, any ServoDriver inside."""

    protocol = ServoDriver

    @dataclasses.dataclass(frozen=True)
    class Config(PartComponent.Config):
        """The diagnostics' spec and thresholds (the component's, never the driver's)."""

        dx: ServoDiagnostics = live(ServoDiagnostics())

    set_state = In("control/ServoCommand", optional=True)
    set_config = In("control/ServoConfig", optional=True, fresh=True)
    current_state = Out("control/ServoState")

    machine = "servo.scxml"  # the part rows + a latched board fault -> maintenance.faulted

    def machine_inputs(self) -> dict[str, Any]:
        """`fault_code`: the reading's ServoState.fault (0 = none); the largest code when there are several."""
        fault = getattr(self.state.reading, "fault", None)
        codes = [abs(int(code)) for code in (fault if fault is not None else ())]
        return {"fault_code": max(codes, default=0)}
    current_config = Out("control/ServoConfig", retain=1)

    def act(self, inputs: dict[str, Any]) -> None:
        command = inputs.get("set_state")
        if command is not None:
            self._call("set_state", self.driver.command, command)

    def observe(self, reading: Any, inputs: dict[str, Any], publish: set[str], *, changed: bool) -> dict[str, Any]:
        self.state.reading = reading
        if reading is not None:
            self.state.current_state = reading
        return {"current_state": reading}

    def dx_spec(self) -> ServoDiagnostics:
        """Config.dx with its saturation and over-speed caps from the settings as they last read back. WHY cached on
        both objects' identity: robot_diagnostics compiles a spec once per object, so a new spec every read would
        recompile it every read."""
        spec, settings = self.config.dx, self.state.current_config
        cached = self.__dict__.get("_dx_spec")
        if cached is None or cached[0] is not spec or cached[1] is not settings:
            cached = (spec, settings, spec.with_settings(settings) if settings is not None else spec)
            self.__dict__["_dx_spec"] = cached
        return cached[2]


__all__ = ["ServoComponent"]
