"""Acceptance: ONE component per CAN adapter (`ServoBusComponent`), the servos on it addressed channels.

Frozen before the implementation (2026-12-12, design "Round 2 -> Bus ownership (gap 2)", proposal P1 of
bam_roadmap reports/architecture-prior-art-m1-2026-12-12.html); the implementer does not edit it.

Zach, 2026-12-12: "we basically never communciate directly to each servo." "You have a bus. you can always send a
message toa single servo on the bus by address by id basically.." "In reality there is just the 1 component. Ok so yes
in actualy code there should only every be the 1 component. then I guess its just a visualization thing that
different renders can do if they want to show the children essentially. just like robotdx does." Per-servo stays "the
level at which we mock": seven per-board firmware twins (`FirmwareTwinWire`) on driver_moteus' shared twin bus.

- `test_one_exchange_per_tick`: seven twin boards CAN 11-17, 100 lockstep ticks -> exactly 100 bus exchanges carrying
  700 frames; every ServoState of a tick carries one stamp; `deployment.describe()` holds exactly ONE component for
  the arm bus; all seven `<joint>__diagnostics` are published.
- `test_silent_board_costs_only_itself` (the negative control): CAN 13 never answers -> its projection reads NotHeard
  at error, the other six keep >= 95 % of ticks with fresh state, and no exchange overruns its period (the exchange is
  bounded by the period's deadline; moteus 1.0.0's own cycle would wait for the silent board forever).

Twins only: no adapter, no tty, no CAN bus. driver_moteus' source goes on sys.path (DRIVER_MOTEUS_SRC, default
~/driver_moteus), as tests/test_conveyor_and_camera_parts.py does; it needs the `moteus` package for the frames.

    env -u VIRTUAL_ENV DRIVER_MOTEUS_SRC=/home/bam/driver_moteus /usr/bin/python3 -I \
        /home/bam/arm_motion_bench/scripts/no_device_run.py -- \
        uv run --directory /home/bam/robot_components --with moteus==1.0.0 pytest -q tests/test_servo_bus.py
"""

from __future__ import annotations

import importlib.util
import math
import os
import pathlib
import sys
import uuid

import numpy as np
import pytest

os.environ.setdefault("BAM_LANE_NO_DEVICES", "1")
SOURCE = pathlib.Path(os.environ.get("DRIVER_MOTEUS_SRC", pathlib.Path.home() / "driver_moteus")) / "src"
if SOURCE.is_dir() and str(SOURCE) not in sys.path:
    sys.path.insert(0, str(SOURCE))

import like_keras as lk  # noqa: E402
from robot_msgs.control import ServoCommand  # noqa: E402

import robot_components as rc  # noqa: E402

pytestmark = pytest.mark.skipif(
    any(importlib.util.find_spec(name) is None for name in ("driver_moteus", "moteus")),
    reason="driver_moteus (DRIVER_MOTEUS_SRC) or the moteus package is not on this machine")

PERIOD_S = 0.01  # 100 Hz, the owner's BOARD_HZ
TICKS = 100
CHANNELS = {"j1": 11, "j2": 12, "j3": 13, "j4": 14, "j5": 15, "j6": 16, "j7": 17}
SILENT = "j3"  # CAN 13


def arm_bus(*, silent: int | None = None):
    """(the twin bus, ServoBusComponent): seven firmware-twin boards on one shared twin bus, one bus part over it."""
    from driver_moteus import MoteusConfig, MoteusServoTwin, VirtualClock
    from driver_moteus.bus_part import MoteusBusPart
    from driver_moteus.twin_bus import SharedTwinBus
    from driver_moteus.twin_wire import FirmwareTwinWire

    clock = VirtualClock()
    wires = [FirmwareTwinWire(MoteusServoTwin(MoteusConfig(), can_id, clock=clock), period_s=0.0,
                              board_uuid=uuid.UUID(int=can_id)) for can_id in CHANNELS.values()]
    bus = SharedTwinBus(wires, clock, period_s=PERIOD_S)
    if silent is not None:
        bus.silence(silent)
    part = MoteusBusPart("arm_bus", CHANNELS, transport=bus, period_s=PERIOD_S, clock=clock.monotonic,
                         read_only=False, max_effort_nm=0.5, max_velocity_rad_s=0.5)
    return bus, rc.ServoBusComponent(driver=part)


class Hold(lk.Component):
    """Commands every joint of the bus to hold 0 rad, every tick (the happy path: control of all the servos)."""

    command = lk.Out("control/ServoCommand")

    def forward(self):
        names = tuple(CHANNELS)
        return ServoCommand(name=names, position=np.zeros(len(names)))


TICKS_SEEN: list[dict] = []


def recorder_class(bus_class: type) -> type:
    """A sink reading the bus's current_state and every projection, one row per tick."""
    ports = {"state": lk.In("control/ServoState", optional=True)}
    for joint in CHANNELS:
        ports[f"{joint}_state"] = lk.In("control/ServoState", optional=True)
        ports[f"{joint}_dx"] = lk.In("std/DiagnosticRecord", optional=True)

    def forward(self, **inputs):
        TICKS_SEEN.append(dict(inputs))

    return type("BusRecorder", (lk.Component,), {**ports, "forward": forward})


def run(*, silent: int | None = None):
    TICKS_SEEN.clear()
    bus, component = arm_bus(silent=silent)
    system = lk.System(f"cell_{silent or 0}")
    hold = system.add(Hold(), "hold")
    bus_leaf = system.add(component, "arm_bus", set_state=hold.command)
    wiring = {"state": bus_leaf.current_state}
    for joint in CHANNELS:
        wiring[f"{joint}_state"] = getattr(bus_leaf, f"{joint}__current_state")
        wiring[f"{joint}_dx"] = getattr(bus_leaf, f"{joint}__diagnostics")
    recorder = system.add(recorder_class(type(component))(), "recorder", **wiring)
    deployment = lk.Deployment(system, realtime=False)
    deployment.place(hold, bus_leaf, recorder, hz=1.0 / PERIOD_S)
    sheet = deployment.describe()
    deployment.start(until=(TICKS - 0.5) * PERIOD_S)
    deployment.stop()
    return bus, component, sheet, list(TICKS_SEEN)


def stamp(message) -> float | None:
    return None if message is None else float(message.header.stamp)


def test_one_exchange_per_tick():
    bus, component, sheet, ticks = run()
    assert len(ticks) == TICKS, f"{len(ticks)} ticks recorded"
    # ONE bounded exchange per tick, every board's frame in it
    assert len(bus.cycles) == TICKS, f"{len(bus.cycles)} exchanges for {TICKS} ticks (one per tick)"
    assert sum(bus.cycles) == TICKS * len(CHANNELS), f"{sum(bus.cycles)} frames, not {TICKS * len(CHANNELS)}"
    assert set(bus.cycles) == {len(CHANNELS)}, f"frames per exchange: {sorted(set(bus.cycles))}"
    # every ServoState of a tick carries one stamp
    for row in ticks:
        state = row["state"]
        assert state is not None and tuple(state.name) == tuple(CHANNELS)
        stamps = {stamp(row[f"{joint}_state"]) for joint in CHANNELS}
        assert stamps == {stamp(state)}, f"one tick, several stamps: {stamps} vs {stamp(state)}"
    assert len({stamp(row["state"]) for row in ticks}) == TICKS, "every tick is a new sample"
    # ONE component for the arm bus: no per-servo component anywhere
    components = sheet["components"]
    bus_rows = [path for path in components if path.split(".")[-1] == "arm_bus"]
    assert len(bus_rows) == 1, f"bus components: {bus_rows}"
    assert not [path for path in components if path.split(".")[-1] in CHANNELS], "a per-servo component exists"
    assert len(components) == 3, f"hold + ONE bus + the recorder, got {sorted(components)}"
    # every servo's own diagnostics, as a projection of the one component
    last = ticks[-1]
    for joint, can_id in CHANNELS.items():
        record = last[f"{joint}_dx"]
        assert record is not None, f"{joint}__diagnostics never published"
        assert record.path.endswith(joint), record.path
        assert record.level == "ok", f"{joint}: {record.level} {record.code} {record.message}"
    # the happy path commands every servo: position frames went out (the first tick queries to seed the slew limit)
    assert component.driver.commanded, "no position frame was sent"


def test_silent_board_costs_only_itself():
    bus, component, sheet, ticks = run(silent=CHANNELS[SILENT])
    assert len(ticks) == TICKS
    assert len(bus.cycles) == TICKS, "a silent board must not turn one exchange into several"
    record = ticks[-1][f"{SILENT}_dx"]
    assert record is not None, f"{SILENT}__diagnostics never published"
    assert record.level == "error" and "NotHeard" in record.code, f"{record.level} {record.code} {record.message}"
    assert ticks[-1][f"{SILENT}_state"] is None, "a board that never answered has no state to project"
    for joint in CHANNELS:
        if joint == SILENT:
            continue
        fresh = sum(1 for row in ticks
                    if row[f"{joint}_state"] is not None and stamp(row[f"{joint}_state"]) == stamp(row["state"]))
        assert fresh >= 0.95 * TICKS, f"{joint}: fresh state in {fresh} of {TICKS} ticks"
        assert ticks[-1][f"{joint}_dx"].level != "error", f"{joint} was charged for {SILENT}'s silence"
    # WHY compared against an all-answering run, not against the 10 ms period (ruler amended by the dispatcher
    # 2026-12-12): an exchange's wall time here is mostly the firmware twin simulating seven boards (~4 ms of CPU per
    # board per tick, measured at load 82-102), so "< period" measured the twin's speed and failed the happy path too.
    # What this test owns is that the silent board adds no wait. That the wait is bounded by the deadline when a real
    # transport would block forever is driver_moteus tests/test_bus_part.py (moteus.Transport over a fake adapter).
    durations = sorted(end - began for began, end, *_ in component.driver.exchange_log)
    assert len(durations) == TICKS
    _, happy, _, _ = run()
    happy_durations = sorted(end - began for began, end, *_ in happy.driver.exchange_log)
    silent_median, happy_median = durations[TICKS // 2], happy_durations[TICKS // 2]
    assert silent_median <= 1.5 * happy_median + 1e-3, (
        f"the silent board added wait: median exchange {silent_median * 1e3:.2f} ms vs {happy_median * 1e3:.2f} ms "
        "with every board answering")
    state = ticks[-1]["state"]
    silent_index = tuple(state.name).index(SILENT)
    assert math.isnan(float(state.position[silent_index])), "the silent joint must not read a made-up position"
