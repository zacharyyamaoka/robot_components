"""The cell's State Machine: the core's error, the diagnostics, `control` and the type's own facts in; the machine's
state (`sm_state`) kept, and `status` (robot_msgs std.MODES) out.

    from robot_components.status import machine, step

    servo = machine("servo.scxml")
    sm_state, status = step(servo, "", part_inputs(driver_status="operational", diagnostics_level="ok"))
    # -> ("ready", "operational")

Zach's Sep 4 component drawing ("Comopnent is the cell of the system", vault `Projects/bbox-ui/Components/DP -
Component.md`): a State Machine box fed by Error, diagnostics() and `(Bool) control`, whose one output is `status`.
Zach, 2026-12-11: "the robot component would hold the state machine state basically in a thing. We can call it like SM
state ... it's just up for the component to kind of pass it the events, I guess, and the inputs, just provide it the
context ... just like the behavior tree, where our role is just to provide the state machine with context."

So the machine is a file (W3C SCXML, `machines/<type>.scxml`, stepped by robot_state_machine on the stock
python-statemachine engine, docs/peps/0004 and 0007); the component keeps its state in `state.sm_state` and gives it
context every step. Each part machine nests its states inside five boxes named for std.MODES, so the status is the box
the state sits in (`Machine.box_of`): fine-grained inside (`faulted`, `colour_only`, `bus_off`), the same five
readiness words outside. The rows common to every part are PEP 0003's table (tests/test_status_machine.py checks
each machine against it, frozen).

WHY status is published lazily (Zach, 2026-12-11: "Only on changes do we basically emit it ... our preferred one
should be lazy"): `RobotComponent._status` publishes `status` when the box changes and on `get_status`, never per
tick; the ~1 Hz DiagnosticRecord carries the same mode as its heartbeat, so a consumer that joins late still learns it.

Imports robot_msgs and robot_state_machine only (no like_keras), so a script or a viewer can run a machine alone.
"""

from __future__ import annotations

import functools
from pathlib import Path
from typing import Any, Mapping

from robot_msgs.std.diagnostic_record import MODES
from robot_state_machine import Machine, load_machine

MACHINES = Path(__file__).parent / "machines"
"""The standard machines: part (any part), servo, camera, rgbd_camera, can_bus, conveyor, switch, robot."""

DRIVER_OWNED = ("initialization", "software_update")
"""The lifecycle phases a driver reports that the component passes through unchanged (PEP 0003 row 3)."""


@functools.lru_cache(maxsize=None)
def machine(name: str | Path) -> Machine:
    """A machine by file name in `machines/` (or any path), loaded once per process and checked: its boxes must be
    exactly robot_msgs std.MODES, so whatever state it is in, its status is a std.MODES word."""
    path = Path(name) if Path(name).is_absolute() else MACHINES / name
    loaded = load_machine(path)
    boxes = {loaded.box_of(state) for state in loaded.states}
    if not boxes <= set(MODES):
        raise ValueError(f"{path.name}: its boxes {sorted(boxes - set(MODES))} are not robot_msgs std.MODES; every "
                         f"state must sit inside one of {MODES}")
    return loaded


def part_inputs(*, error: bool = False, diagnostics_level: str = "unknown", control_enabled: bool = True,
                driver_status: str | None = None, lifecycle: str = "active") -> dict[str, Any]:
    """The inputs every part machine reads, from what the component has this step:

    - `error`: the core raised this step (a part: its driver's `read()`);
    - `diagnostics_level`: the newest DiagnosticRecord's level (`"unknown"` before the first evaluation);
    - `control_enabled`: the `control` input, as held (True unless a False arrived);
    - `driver_status`: what the driver's `status()` said, or None when it raised;
    - `lifecycle`: like_keras A88's lifecycle state (`"active"` while the component steps)."""
    # WHY driver_answered is computed here, not in the SCXML: the engine's safe expression language has no `not in`,
    # and "is it one of MODES" is a fact about robot_msgs, not a row of the table.
    answered = driver_status is not None and driver_status in MODES
    return {"driver_answered": answered, "driver_status": driver_status if answered else "offline",
            "error": bool(error), "diagnostics_level": diagnostics_level, "control_enabled": bool(control_enabled),
            "lifecycle": str(lifecycle)}


def step(machine: Machine, sm_state: str, inputs: Mapping[str, Any]) -> tuple[str, str]:
    """One tick: (the machine's state after it, the status = the std.MODES box that state sits in).

    `sm_state` "" (or a state this machine does not have, e.g. after a live swap of the file) starts from its initial
    state; a std.MODES word starts from that box's first state, so a caller that only kept a status still works."""
    known = sm_state in machine.states or sm_state in machine.groups
    after = machine.step(sm_state if known else None, inputs, event="tick")
    return after, machine.box_of(after)


def robot_inputs(part_statuses: Mapping[str, str], *, control_enabled: bool = True, homed: bool = False,
                 homing: bool = False, busy: bool = False) -> dict[str, Any]:
    """The robot machine's inputs (machines/robot.scxml) from every part's published status, by part path, plus what
    only the robot knows. WHY counts: the robot composes its parts' answers and never reads a driver itself."""
    counts = {mode: 0 for mode in MODES}
    for status in part_statuses.values():
        counts[status if status in MODES else "offline"] += 1  # WHY: a part with no status yet is not reachable yet
    return {"parts_offline": counts["offline"], "parts_updating": counts["software_update"],
            "parts_starting": counts["initialization"], "parts_maintenance": counts["maintenance"],
            "control_enabled": bool(control_enabled), "homed": bool(homed), "homing": bool(homing), "busy": bool(busy)}


def transition(previous_status: str, *, error: bool, diagnostics_level: str, control_enabled: bool,
               driver_status: str | None) -> str:
    """PEP 0003's call, kept: the generic part machine's status after one step, from the last status published.
    A component keeps `sm_state` and calls `step` instead; this answers for a caller that only has a status."""
    return step(machine("part.scxml"), previous_status, part_inputs(
        error=error, diagnostics_level=diagnostics_level, control_enabled=control_enabled,
        driver_status=driver_status))[1]


__all__ = ["DRIVER_OWNED", "MACHINES", "machine", "part_inputs", "robot_inputs", "step", "transition"]
