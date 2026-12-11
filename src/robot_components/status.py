"""The cell's State Machine: the core's error, the diagnostics and `control` in, `status` (robot_msgs std.MODES) out.

    from robot_components.status import transition

    transition("operational", error=False, diagnostics_level="ok", control_enabled=False,
               driver_status="operational")                                         # -> "maintenance"

Zach's Sep 4 component drawing ("Comopnent is the cell of the system", vault `Projects/bbox-ui/Components/DP -
Component.md`): a State Machine box fed by Error (from the result handler), diagnostics() and `(Bool) control`, whose
one output is `status`. This is that box, as a pure function a script can call; `RobotComponent._status` is the shell
that feeds it and publishes its answer when it changes.

The rows, first match wins (each row's WHY is beside it in `transition`):

    | # | when                                                    | status           |
    |---|---------------------------------------------------------|------------------|
    | 1 | the driver's status() raised, or is not a std.MODES     | offline          |
    | 2 | the driver says offline                                 | offline          |
    | 3 | the driver says initialization or software_update       | (the driver's)   |
    | 4 | the core raised this step (error)                       | offline          |
    | 5 | the last status was offline (a clean step now)          | initialization   |
    | 6 | control is disabled                                     | maintenance      |
    | 7 | the driver says maintenance                             | maintenance      |
    | 8 | the diagnostics were never evaluated (level unknown)    | initialization   |
    | 9 | otherwise (diagnostics ok, warn or error)               | operational      |

WHY readiness only, and why these rows — see docs/peps/0003-the-cell-s-status-is-a-pure-state.md.

Since 2026-12-10 the table is a file, `machines/part_status.scxml` (W3C SCXML, each row with its WHY), stepped by
robot_state_machine on the stock python-statemachine engine (docs/peps/0004). Zach: "we need each diagnostics component
to have like a state machine robot_sm or robot_state_machine ... I guess its like robot_behaviour_tree". `transition`
keeps its signature and answers; `PART_STATUS` is the loaded machine, for a viewer or a part that wants its own rows.

Imports robot_msgs and robot_state_machine only (no like_keras), so a script or a viewer can run the table alone.
"""

from __future__ import annotations

from pathlib import Path

from robot_msgs.std.diagnostic_record import MODES
from robot_state_machine import Machine, load_machine

DRIVER_OWNED = ("initialization", "software_update")
"""The lifecycle phases a driver reports that the component passes through unchanged (row 3)."""

PART_STATUS_FILE = Path(__file__).parent / "machines" / "part_status.scxml"
PART_STATUS: Machine = load_machine(PART_STATUS_FILE)
"""The cell's State Machine, loaded once per process; its states are exactly robot_msgs std.MODES."""


def transition(previous_status: str, *, error: bool, diagnostics_level: str, control_enabled: bool,
               driver_status: str | None, machine: Machine = PART_STATUS) -> str:
    """The status after one step, from the last one published (`""` before the first) and this step's inputs.

    - `error`: the component's core raised this step (a part: its driver's `read()`);
    - `diagnostics_level`: the newest DiagnosticRecord's level (`"unknown"` before the first evaluation);
    - `control_enabled`: the `control` input, as held (True unless a False arrived);
    - `driver_status`: what the driver's `status()` said, or None when it raised;
    - `machine`: the SCXML machine to step (a part with its own rows passes its own; same inputs, states in MODES).

    Always returns one of robot_msgs std.MODES."""
    # WHY driver_answered is computed here, not in the SCXML: the engine's safe expression language has no `not in`,
    # and "is it one of MODES" is a fact about robot_msgs, not a row of the table.
    answered = driver_status is not None and driver_status in MODES
    inputs = {"driver_answered": answered, "driver_status": driver_status if answered else "offline", "error": bool(error),
              "diagnostics_level": diagnostics_level, "control_enabled": bool(control_enabled)}
    # WHY "" starts from the machine's initial state (initialization): before the first step the cell has no status,
    # and only a previous `offline` arms row 5 - the same as the code table, where "" never equalled "offline".
    return machine.step(previous_status if previous_status in machine.states else None, inputs, event="tick")


__all__ = ["DRIVER_OWNED", "PART_STATUS", "PART_STATUS_FILE", "transition"]
