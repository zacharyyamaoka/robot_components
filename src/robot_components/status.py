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

Imports robot_msgs only (no like_keras), like the driver protocols, so a script or a viewer can run the table alone.
"""

from __future__ import annotations

from robot_msgs.std.diagnostic_record import MODES

DRIVER_OWNED = ("initialization", "software_update")
"""The lifecycle phases a driver reports that the component passes through unchanged (row 3)."""


def transition(previous_status: str, *, error: bool, diagnostics_level: str, control_enabled: bool,
               driver_status: str | None) -> str:
    """The status after one step, from the last one published (`""` before the first) and this step's inputs.

    - `error`: the component's core raised this step (a part: its driver's `read()`);
    - `diagnostics_level`: the newest DiagnosticRecord's level (`"unknown"` before the first evaluation);
    - `control_enabled`: the `control` input, as held (True unless a False arrived);
    - `driver_status`: what the driver's `status()` said, or None when it raised.

    Always returns one of robot_msgs std.MODES."""
    # 1. WHY: a status() that raises was `offline` before this table existed (kept); and a string outside std.MODES
    #    is never published, because DiagnosticRecord.mode refuses it and the record carries this status.
    if driver_status is None or driver_status not in MODES:
        return "offline"
    # 2. WHY: the driver is the authority on whether its device answers.
    if driver_status == "offline":
        return "offline"
    # 3. WHY: booting and flashing firmware are the driver's own lifecycle phases; reads may fail and control cannot
    #    make it ready meanwhile, so neither an error nor a disable hides what it is doing (DroneCAN's modes, L2).
    if driver_status in DRIVER_OWNED:
        return driver_status
    # 4. WHY: the core raised (bus gone): it produced nothing this step, so to the rest of the system it is as good as
    #    unreachable. Unreachable outranks disabled: a disabled part that stopped answering must look offline.
    if error:
        return "offline"
    # 5. WHY: coming back from offline is a restart from the system's view; DroneCAN enters INITIALIZATION right after
    #    start-up, so one clean step there tells consumers it is back before it says operational.
    if previous_status == "offline":
        return "initialization"
    # 6. WHY: std.MODES has no "disabled"; MAINTENANCE is DroneCAN's "not doing its job on purpose" (calibration, the
    #    bootloader), which is what a deliberately disabled component is. Its reads and diagnostics keep running.
    if not control_enabled:
        return "maintenance"
    # 7. WHY: the driver says it is being worked on (a calibration utility running).
    if driver_status == "maintenance":
        return "maintenance"
    # 8. WHY: robot_msgs LEVELS: "a record nobody evaluated is never green"; until the first diagnostics evaluation
    #    the component has not shown it works.
    if diagnostics_level == "unknown":
        return "initialization"
    # 9. WHY warn and error stay operational: robot_msgs MODES are "Readiness, not severity" (io-diagnostics). The
    #    severity is the DiagnosticRecord's level, published beside this status; folding it in here would say a part
    #    that is hot but working is not ready, and hide which of the two is wrong.
    return "operational"


__all__ = ["DRIVER_OWNED", "transition"]
