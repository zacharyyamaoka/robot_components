"""`CanBusComponent`: one CAN / CAN-FD bus, as its adapter reports it, on the standard part ports, any `CanBusDriver`
inside.

    from robot_components import CanBusComponent
    from robot_drivers.can_bus import IdealCanBus
    from robot_msgs.control import CanBusConfig

    bus = CanBusComponent(driver=IdealCanBus("can0"))   # or driver_moteus' FdcanusbPart: the same class
    out = bus.update()
    out.current_state.state, out.diagnostics.level       # CanBusStatus: active / warning / passive / bus_off
    bus.update(set_config=CanBusConfig(nominal_bitrate=5e5)).current_config

Read-only: a bus adapter is a sensor of the bus its servos share, so it has no `set_state` (robot_drivers' CAN_BUS has
no `command()`; each servo part owns its own frames). What it carries: `current_state` the robot_msgs CanBusStatus,
`set_config` / `current_config` the adapter's CanBusConfig (bitrates, FD, termination), the utilities (check_comms,
reset, identify) on `request` as every part's, and its diagnostics.

WHY robot_diagnostics' CanBusDiagnostics as is (not a spec of this package's own, unlike the switch's): robot_diagnostics
has the can_bus spec (`control/CanBusStatus` in its STANDARD_SPECS), and it checks what robot_drivers' CAN bus page shows:
the ISO 11898-1 bus state (warning / passive warn, bus_off error) and the TEC / REC counters as readings. An fdcanusb
reports flags, not counters (None), and a reading-only task stays out of the rollup, so its diagnostics roll up on the
heartbeat and the bus state alone.

WHY `set_config` / `current_config` typed CanBusConfig: the contract has settings and robot_msgs carries them, as
SwitchComponent types SwitchConfig.

WHY this class and not `robot_components.hardware.part_component(FdcanusbPart(...))` (what robot_drivers' D3 used for
`can_bus` until now): the generated wrapper passes the part's own ports on (read / configure); this one puts the bus on
the standard robot ports with its diagnostics computed inside, as every other part type.
"""

from __future__ import annotations

import dataclasses
from typing import Any

from like_keras.component import In, Out

from robot_components.diagnostics import CanBusDiagnostics
from robot_components.driver_protocols import CanBusDriver
from robot_components.part import PartComponent


class CanBusComponent(PartComponent):
    """One CAN bus on ports, any CanBusDriver inside. Read-only: no `set_state`."""

    protocol = CanBusDriver

    @dataclasses.dataclass(frozen=True)
    class Config(PartComponent.Config):
        """The diagnostics' spec and thresholds (the component's, never the driver's)."""

        dx: CanBusDiagnostics = CanBusDiagnostics()

    set_config = In("control/CanBusConfig", optional=True, fresh=True)
    current_state = Out("control/CanBusStatus")

    machine = "can_bus.scxml"  # the part rows + ISO 11898-1 states: active / error_warning / error_passive, bus_off

    def machine_inputs(self) -> dict[str, Any]:
        """`bus_state`: CanBusStatus.state of the last reading ("active" before the first)."""
        return {"bus_state": getattr(self.state.current_state, "state", "active") or "active"}
    current_config = Out("control/CanBusConfig")

    def activate(self) -> None:
        super().activate()
        # WHY a settings-type check (as CameraComponent checks `kind`): CanBusDriver's calls (read + the part calls) are
        # every sensor's, so the call names cannot tell a bus from a belt or a switch. The settings type is what names a
        # part's contract (robot_drivers' contract_of), and a non-bus's read would publish on a CanBusStatus port.
        # A settings() that raises is not refused here: the reads fail too and the diagnostics say so.
        from robot_msgs.control import CanBusConfig

        try:
            settings = self.driver.settings()
        except Exception:  # noqa: BLE001 - an unreachable adapter is the diagnostics' business, not a type error
            return
        if not isinstance(settings, CanBusConfig):
            raise TypeError(f"{type(self).__name__}(driver={type(self.driver).__name__}): the driver's settings are "
                            f"{type(settings).__name__}, not CanBusConfig, so it is not a CanBusDriver "
                            "(robot_drivers' can_bus outside)")

    def observe(self, reading: Any, inputs: dict[str, Any], publish: set[str], *, changed: bool) -> dict[str, Any]:
        self.state.reading = reading
        if reading is not None:
            self.state.current_state = reading
        return {"current_state": reading}


__all__ = ["CanBusComponent"]
