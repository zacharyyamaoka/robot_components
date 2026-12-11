"""`SwitchComponent`: one relay-switched load (a light; vacuum, air_valve later) on the standard part ports, any
`SwitchDriver` inside.

    from robot_components import SwitchComponent
    from robot_drivers import IdealSwitch
    from robot_msgs.control import SwitchCommand, SwitchSettings

    lamps = SwitchComponent(driver=IdealSwitch("lamps", "light"))   # or driver_iot_relay's LightPart: the same class
    out = lamps.update(set_state=SwitchCommand(name=("lamps",), on=True))
    out.current_state.on, out.diagnostics.level                       # SwitchState: on, as the device reads it back
    lamps.update(set_config=SwitchSettings(watchdog_timeout=10.0)).current_config

A switch is an actuator, so it has the servo's `set_state`. Its last accepted command is re-sent every step, also after
its writer stops (`set_state` reads None): like_keras' retract rule for a non-servo actuator, kept here
(`state.commanded`). WHY (robot_drivers PEP 0003, decision 4): under a board watchdog that re-send IS the keep-alive,
so the lamps stay on while the deployment runs and go dark when it dies. A refusal (the relay reading back other than asked, a closed part) is held in
`state.refusal` and logged, never raised.

WHY `set_config` / `current_config` typed SwitchSettings (unlike the conveyor's untyped ones): robot_msgs carries a
switch's settings (0.35), and this package's runtime depends on robot_msgs (docs/peps/0002), as ServoComponent types
ServoSettings.

WHY this class and not `robot_components.hardware.part_component(LightPart(...))` (what robot_drivers' D3 used for
`switch/light` until now): the generated wrapper passes the part's own ports on (read / command / configure); this one
puts the switch on the standard robot ports with its diagnostics computed inside, as every other part type.
"""

from __future__ import annotations

import dataclasses
from typing import Any

from like_keras.component import In, Out

from robot_components.diagnostics import SwitchDiagnostics
from robot_components.driver_protocols import SwitchDriver
from robot_components.part import PartComponent


class SwitchComponent(PartComponent):
    """One switch on ports, any SwitchDriver inside."""

    protocol = SwitchDriver

    @dataclasses.dataclass(frozen=True)
    class Config(PartComponent.Config):
        """The diagnostics' spec and thresholds (the component's, never the driver's)."""

        dx: SwitchDiagnostics = SwitchDiagnostics()

    @dataclasses.dataclass
    class State(PartComponent.State):
        commanded: Any = None  # the last SwitchCommand the driver accepted, re-sent while no new one arrives

    set_state = In("control/SwitchCommand", optional=True)
    set_config = In("control/SwitchSettings", optional=True, fresh=True)
    current_state = Out("control/SwitchState")
    current_config = Out("control/SwitchSettings")

    def act(self, inputs: dict[str, Any]) -> None:
        command = inputs.get("set_state")
        if command is None:
            if self.state.commanded is not None:  # the writer stopped: keep feeding the watchdog the last command
                self._call("set_state", self.driver.command, self.state.commanded)
            return
        _, error = self._call("set_state", self.driver.command, command)
        if error is None:
            self.state.commanded = command

    def observe(self, reading: Any, inputs: dict[str, Any], publish: set[str], *, changed: bool) -> dict[str, Any]:
        self.state.reading = reading
        if reading is not None:
            self.state.current_state = reading
        return {"current_state": reading}


__all__ = ["SwitchComponent"]
