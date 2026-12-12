"""`ConveyorComponent`: one conveyor belt on the standard part ports, any `ConveyorDriver` inside.

    import math
    import numpy as np
    from robot_components import ConveyorComponent
    from robot_drivers import IdealConveyor
    from robot_msgs.control import ServoCommand

    belt = ConveyorComponent(driver=IdealConveyor("belt"))      # or driver_moteus' ConveyorPart: the same class
    out = belt.update(set_state=ServoCommand(name=("belt",), position=np.array([math.nan]), velocity=np.array([0.04])))
    out.current_state.velocity, out.diagnostics.level             # JointState: travel m, speed m/s

A belt is an actuator, so it has the servo's `set_state` (latest: the newest speed is applied every step, as the board's
watchdog wants a frame every cycle). A refusal (a read-only part, a finite position, a latched fault) is held in
`state.refusal` and logged, never raised. Its settings (`set_config` / `current_config`) are robot_drivers'
ConveyorConfig (max_speed, acceleration).

WHY `set_config` / `current_config` stay RobotComponent's untyped ports (`object`): ConveyorConfig is robot_drivers'
type, not a robot_msgs message, and this package's runtime depends on robot_msgs alone (docs/peps/0002). Type them when
robot_msgs carries a conveyor's settings.

WHY this class and not `robot_components.hardware.part_component(ConveyorPart(...))` (driver_moteus conveyor.py's NOTE,
written before it existed): the generated wrapper passes the part's own ports on (read / command / configure); this one
puts the belt on the standard robot ports with its diagnostics computed inside, as every other part type.
"""

from __future__ import annotations

import dataclasses
from typing import Any

from like_keras.component import In, Out
from like_keras.config import live

from robot_components.diagnostics import ConveyorDiagnostics
from robot_components.driver_protocols import ConveyorDriver
from robot_components.part import PartComponent


class ConveyorComponent(PartComponent):
    """One conveyor belt on ports, any ConveyorDriver inside."""

    protocol = ConveyorDriver

    @dataclasses.dataclass(frozen=True)
    class Config(PartComponent.Config):
        """The diagnostics' spec and thresholds (the component's, never the driver's)."""

        dx: ConveyorDiagnostics = live(ConveyorDiagnostics())

    set_state = In("control/ServoCommand", optional=True)
    current_state = Out("sensor/JointState")

    machine = "conveyor.scxml"  # the part rows + inside operational: running or stopped

    def machine_inputs(self) -> dict[str, Any]:
        """`moving`: the belt speed read back is not zero."""
        velocity = getattr(self.state.current_state, "velocity", None)
        return {"moving": velocity is not None and len(velocity) > 0 and abs(float(velocity[0])) > 0.0}

    def act(self, inputs: dict[str, Any]) -> None:
        command = inputs.get("set_state")
        if command is not None:
            self._call("set_state", self.driver.command, command)

    def observe(self, reading: Any, inputs: dict[str, Any], publish: set[str], *, changed: bool) -> dict[str, Any]:
        self.state.reading = reading
        if reading is not None:
            self.state.current_state = reading
        return {"current_state": reading}


__all__ = ["ConveyorComponent"]
