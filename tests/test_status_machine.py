"""The cell's status machine as an SCXML file answers exactly what the 9-row code table answered (PEP 0004).

The ruler is frozen: `table_as_code` below is status.py's `transition` as it was at 28bdc63 (PEP 0003), copied
verbatim. The SCXML machine must agree with it on every combination of its inputs, not on a sample.
"""

import itertools

from robot_msgs.std.diagnostic_record import LEVELS, MODES

from robot_components.status import PART_STATUS, PART_STATUS_FILE, transition


DRIVER_OWNED = ("initialization", "software_update")
"""The lifecycle phases a driver reports that the component passes through unchanged (row 3)."""


def table_as_code(previous_status: str, *, error: bool, diagnostics_level: str, control_enabled: bool,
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


def test_the_machine_is_the_table_on_every_input():
    previous = ("", *MODES)
    drivers = (None, "bogus", *MODES)
    checked = 0
    for prev, error, level, enabled, driver in itertools.product(previous, (False, True), ("unknown", *LEVELS),
                                                                 (True, False), drivers):
        kwargs = dict(error=error, diagnostics_level=level, control_enabled=enabled, driver_status=driver)
        assert transition(prev, **kwargs) == table_as_code(prev, **kwargs), (prev, kwargs)
        checked += 1
    assert checked == len(previous) * 2 * (1 + len(LEVELS)) * 2 * len(drivers)


def test_the_machine_states_are_robot_msgs_modes():
    assert set(PART_STATUS.states) == set(MODES)
    assert PART_STATUS.check() == []
    assert PART_STATUS_FILE.name == "part_status.scxml"
