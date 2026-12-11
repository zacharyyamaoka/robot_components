"""`ServoComponent`: one servo on the standard part ports, any `ServoDriver` inside.

    from robot_components import ServoComponent
    from robot_models.interfaces import GenericServo

    servo = ServoComponent(driver=GenericServo("hinge"))     # or driver_moteus' MoteusServoPart: the same class
    out = servo.update(set_state=ServoCommand(name=("hinge",), position=np.array([0.05])))
    out.current_state, out.current_config, out.diagnostics

`set_state` is latest (the newest command is applied every step, as a bus stream is); `set_config` and `request` are
applied once. The diagnostics come from the driver's state alone: `ServoDiagnostics` (pure data) evaluated by
`robot_components.diagnostics.evaluate`, which a script can call too.
"""

from __future__ import annotations

import dataclasses
from typing import Any

from like_keras.component import In, Out

from robot_components.diagnostics import ServoDiagnostics
from robot_components.driver_protocols import ServoDriver
from robot_components.part import PartComponent


class ServoComponent(PartComponent):
    """One servo on ports, any ServoDriver inside."""

    protocol = ServoDriver

    @dataclasses.dataclass(frozen=True)
    class Config(PartComponent.Config):
        """The diagnostics' spec and thresholds (the component's, never the driver's)."""

        dx: ServoDiagnostics = ServoDiagnostics()

    set_state = In("control/ServoCommand", optional=True)
    set_config = In("control/ServoSettings", optional=True, fresh=True)
    current_state = Out("control/ServoState")
    current_config = Out("control/ServoSettings")

    def act(self, inputs: dict[str, Any]) -> None:
        command = inputs.get("set_state")
        if command is not None:
            self._call("set_state", self.driver.command, command)

    def observe(self, reading: Any, inputs: dict[str, Any], publish: set[str], *, changed: bool) -> dict[str, Any]:
        self.state.reading = reading
        if reading is not None:
            self.state.current_state = reading
        self._unchanged(float(reading.header.stamp) if reading is not None else None)
        return {"current_state": reading}


__all__ = ["ServoComponent"]
