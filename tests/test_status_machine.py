"""Every standard machine (machines/*.scxml) answers PEP 0003's table, and the robot machine rolls parts up.

The ruler is frozen: `table_as_code` below is status.py's `transition` as it was at 28bdc63 (PEP 0003), copied
verbatim. Each PART machine must agree with it on every combination of the part inputs (its own inputs at their
defaults), not on a sample, and must carry the same part rows in the same order.
"""

import itertools

import pytest
from robot_msgs.std.diagnostic_record import LEVELS, MODES

from robot_components.status import MACHINES, machine, part_inputs, robot_inputs, step, transition

PART_MACHINES = sorted(path.name for path in MACHINES.glob("*.scxml") if path.name != "robot.scxml")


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



def every_part_input():
    for prev, error, level, enabled, driver in itertools.product(("", *MODES), (False, True), ("unknown", *LEVELS),
                                                                 (True, False), (None, "bogus", *MODES)):
        yield prev, dict(error=error, diagnostics_level=level, control_enabled=enabled, driver_status=driver)


def test_transition_is_the_table_on_every_input():
    checked = 0
    for prev, kwargs in every_part_input():
        assert transition(prev, **kwargs) == table_as_code(prev, **kwargs), (prev, kwargs)
        checked += 1
    assert checked == 6 * 2 * 5 * 2 * 7


@pytest.mark.parametrize("name", PART_MACHINES)
def test_every_part_machine_is_the_table_when_its_own_inputs_rest(name):
    """Its status (the box its state sits in) matches the table, starting from each box's first state."""
    loaded = machine(name)
    for prev, kwargs in every_part_input():
        _, status = step(loaded, prev, part_inputs(**kwargs))
        assert status == table_as_code(prev, **kwargs), (name, prev, kwargs)


@pytest.mark.parametrize("name", PART_MACHINES)
def test_every_part_machine_carries_the_part_rows_in_order(name):
    """The rows common to every part are the same conds in the same order (each type's own rows may sit between)."""
    base = [(row.cond, row.target) for row in machine("part.scxml").transitions]
    rows = [(row.cond, row.target) for row in machine(name).transitions]
    positions = [rows.index(row) for row in base if row != (None, "ready")]
    assert positions == sorted(positions), name
    assert machine(name).check() == []
    assert {machine(name).box_of(state) for state in machine(name).states} == set(MODES)


def test_type_rows():
    servo, camera, rgbd, bus = (machine(n) for n in ("servo.scxml", "camera.scxml", "rgbd_camera.scxml",
                                                      "can_bus.scxml"))
    ok = part_inputs(driver_status="operational", diagnostics_level="ok")
    assert step(servo, "ready", {**ok, "fault_code": 33}) == ("faulted", "maintenance")
    assert step(servo, "faulted", ok) == ("ready", "operational"), "a cleared fault is ready again"
    assert step(camera, "streaming", {**ok, "color_enabled": False}) == ("stream_off", "operational")
    assert step(rgbd, "streaming", {**ok, "depth_enabled": False}) == ("colour_only", "operational")
    assert step(bus, "active", {**ok, "bus_state": "bus_off"}) == ("bus_off", "offline")
    assert step(bus, "bus_off", ok) == ("restarting", "initialization"), "back from bus-off is a restart"
    assert step(bus, "restarting", {**ok, "bus_state": "passive"}) == ("error_passive", "operational")


def test_the_robot_is_as_ready_as_its_least_ready_part():
    robot = machine("robot.scxml")
    ready = {"arm.j1": "operational", "arm.j2": "operational", "cam": "operational"}
    assert step(robot, "", robot_inputs(ready)) == ("needs_homing", "initialization")
    assert step(robot, "", robot_inputs(ready, homing=True)) == ("homing", "initialization")
    assert step(robot, "", robot_inputs(ready, homed=True)) == ("idle", "operational")
    assert step(robot, "idle", robot_inputs(ready, homed=True, busy=True)) == ("busy", "operational")
    faulted = {**ready, "arm.j2": "maintenance"}
    assert step(robot, "busy", robot_inputs(faulted, homed=True)) == ("part_in_maintenance", "maintenance")
    gone = {**faulted, "cam": "offline"}
    assert step(robot, "busy", robot_inputs(gone, homed=True)) == ("part_offline", "offline")


LIFECYCLE_LEAVES = {"finalized": ("finalized", "offline"), "error_processing": ("error_processing", "offline"),
                    "unconfigured": ("unconfigured", "initialization"), "inactive": ("inactive", "maintenance")}


@pytest.mark.parametrize("name", PART_MACHINES)
def test_the_lifecycle_is_the_outer_level_and_outranks_every_part_row(name):
    """Zach, 2026-12-12: "Lifecycle outer / mode/readiness / Activity". like_keras A88's lifecycle, agreed with that
    lane: unconfigured -> initialization, inactive -> maintenance, finalized / error_processing -> offline."""
    loaded = machine(name)
    for lifecycle, expected in LIFECYCLE_LEAVES.items():
        for prev, kwargs in every_part_input():
            assert step(loaded, prev, part_inputs(**kwargs, lifecycle=lifecycle)) == expected, (name, lifecycle, prev)
    ok = part_inputs(driver_status="operational", diagnostics_level="ok")
    assert step(loaded, "inactive", ok)[1] == "operational", "activated again: back to work"
    assert step(loaded, "finalized", ok) == ("restarting", "initialization"), "back from offline is a restart"
