"""The cell's State Machine: robot_state_machine's standard machines, re-exported where robot_components' callers
already import them (`from robot_components.status import machine, part_inputs, step`).

WHY a re-export (Zach, 2026-12-12: "robot components basically like imports this and then kinda wires them together
with the rest of the stuff there"; robot_state_machine PEP 0003, State API v1): the machines, what each type reads and
that it answers a std.MODES word live in robot_state_machine and are versioned there. robot_components only feeds a
component's context in (`RobotComponent._machine_inputs`) and publishes what comes out (the `lifecycle`, `mode` and
`activity` ports, PEP 0010). A type names its machine by file (`machine = "servo.scxml"`).
"""

from __future__ import annotations

from robot_state_machine.standard import (DRIVER_OWNED, MACHINES, machine, part_inputs, robot_inputs, step,
                                          transition)

__all__ = ["DRIVER_OWNED", "MACHINES", "machine", "part_inputs", "robot_inputs", "step", "transition"]
