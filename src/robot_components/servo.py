"""`ServoComponent`: one servo on the standard part ports, any `ServoDriver` inside.

    from robot_components import ServoComponent
    from robot_models.interfaces import GenericServo

    servo = ServoComponent(driver=GenericServo("hinge"))     # or driver_moteus' MoteusServoPart: the same class
    out = servo.update(set_state=ServoCommand(name=("hinge",), position=np.array([0.05])))
    out.current_state, out.current_config, out.diagnostics

`set_state` is latest (the newest command is applied every step, as a bus stream is); `set_config` and `request` are
applied once. The diagnostics come from the driver's state alone, by `servo_finding`, a pure rule a script can call.
"""

from __future__ import annotations

import dataclasses
from typing import TYPE_CHECKING, Any

from like_keras.component import In, Out

from robot_components.part import PartComponent
from robot_components.robot import Finding
from robot_components.driver_protocols import ServoDriver

if TYPE_CHECKING:
    from robot_msgs.control import ServoSettings, ServoState


def _first(values: Any) -> float | None:
    if values is None:
        return None
    flat = values.reshape(-1) if hasattr(values, "reshape") else list(values)
    return float(flat[0]) if len(flat) else None


def servo_finding(reading: ServoState | None, settings: ServoSettings | None, config: Any,
                  *, unchanged_steps: int) -> Finding | None:
    """The servo's health from its state alone: None when healthy, else the first rule that fires, worst first."""
    if reading is None:
        return "error", "NoState", "the driver returned no state"
    fault = _first(reading.fault)
    if fault:
        return "error", f"ServoFault.{int(fault)}", f"the driver reports fault {int(fault)}"
    temperature = _first(reading.temperature)
    if temperature is not None and temperature > config.max_temperature_c:
        return "warn", "OverTemperature", f"{temperature:.1f} C is over {config.max_temperature_c:.1f} C"
    if unchanged_steps >= config.stale_steps:
        return "warn", "StateStale", f"the state's stamp has not moved for {unchanged_steps} steps"
    effort, max_effort = _first(reading.effort), getattr(settings, "max_effort", None)
    if effort is not None and max_effort and abs(effort) >= config.saturation_fraction * max_effort:
        return "warn", "EffortSaturated", f"effort {effort:.3f} N.m is at its limit {max_effort:.3f} N.m"
    velocity, max_velocity = _first(reading.velocity), getattr(settings, "max_velocity", None)
    if velocity is not None and max_velocity and abs(velocity) > config.overspeed_fraction * max_velocity:
        return "warn", "OverSpeed", f"velocity {velocity:.3f} rad/s is over its limit {max_velocity:.3f} rad/s"
    return None


class ServoComponent(PartComponent):
    """One servo on ports, any ServoDriver inside."""

    protocol = ServoDriver

    @dataclasses.dataclass(frozen=True)
    class Config(PartComponent.Config):
        """The diagnostic rules' thresholds (the component's, never the driver's)."""

        max_temperature_c: float = 80.0  # WHY 80 C: moteus r4.11's derating starts at 50 C over a 30 C ambient
        saturation_fraction: float = 0.98  # |effort| at this fraction of max_effort or more: saturated
        overspeed_fraction: float = 1.1  # |velocity| over max_velocity by more than this: over speed

    set_state = In("control/ServoCommand", optional=True)
    set_config = In("control/ServoSettings", optional=True, fresh=True)
    current_state = Out("control/ServoState")
    current_config = Out("control/ServoSettings")

    def act(self, inputs: dict[str, Any]) -> None:
        command = inputs.get("set_state")
        if command is not None:
            self._call("set_state", self.driver.command, command)

    def observe(self, reading: Any, inputs: dict[str, Any], publish: set[str], *,
                changed: bool) -> tuple[dict[str, Any], Finding | None]:
        if reading is not None:
            self.state.current_state = reading
        unchanged = self._unchanged(float(reading.header.stamp) if reading is not None else None)
        finding = servo_finding(reading, self.state.current_config, self.config, unchanged_steps=unchanged)
        return {"current_state": reading}, finding


__all__ = ["ServoComponent", "servo_finding"]
