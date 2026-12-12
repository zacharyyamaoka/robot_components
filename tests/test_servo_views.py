"""Acceptance: each servo on a bus is a VIEW of its ServoBusComponent (like_keras.view, CONTRACT §15 A96), written first.

Zach, 2026-12-12: "For me projection is exactly the right word its a view." "just like kina like batch assign
confugiruations." "nothing else can talk to thoose coponents expect via the parent component BUT we still kinda want to
treat them as components." "this is nice beacuse then we can configure, get/set state, we do everything with them like
they are their own component." "these servos can just live within the servo Component bus."

- `arm_bus.j1.current_state` / `.diagnostics` / `.current_config` and `arm_bus.j3.set_config` wire by address; on the
  wire they stay the bus's `j1__current_state` ... ports (tests/test_servo_bus.py keeps passing unchanged);
- writes to several servos' `set_config` in one tick land in the bus's ONE step as ONE batch (`configure_channels`);
- `describe()` lists the seven servos under the bus: {"views": {"j1": {"of": ..., "kind": "ServoView", ...}}};
- refused: placing a servo, adding one to a System, a servo view kind with a forward; a per-servo set_config on a
  driver that configures only the bus as a whole is refused with the reason, and the bus keeps running.

Twins only (the same seven firmware-twin boards as test_servo_bus.py):

    env -u VIRTUAL_ENV DRIVER_MOTEUS_SRC=/home/bam/driver_moteus-servobus /usr/bin/python3 -I \
        /home/bam/arm_motion_bench/scripts/no_device_run.py -- \
        uv run --directory /home/bam/robot_components --with moteus==1.0.0 pytest -q tests/test_servo_views.py
"""

from __future__ import annotations

import importlib.util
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
from like_keras.view import Views  # noqa: E402
from robot_msgs.control import ServoCommand, ServoConfig  # noqa: E402

import robot_components as rc  # noqa: E402

pytestmark = pytest.mark.skipif(
    any(importlib.util.find_spec(name) is None for name in ("driver_moteus", "moteus")),
    reason="driver_moteus (DRIVER_MOTEUS_SRC) or the moteus package is not on this machine")

PERIOD_S = 0.01
TICKS = 20
CHANNELS = {"j1": 11, "j2": 12, "j3": 13, "j4": 14, "j5": 15, "j6": 16, "j7": 17}
HERE = "test_servo_views.py"


def bus_part(*, per_channel: bool):
    """A twin MoteusBusPart over seven firmware-twin boards; with `per_channel`, a test double that also configures
    channels one by one, in ONE call per batch (`configure_channels`), keeping each batch it was handed."""
    from driver_moteus import MoteusConfig, MoteusServoTwin, VirtualClock
    from driver_moteus.bus_part import MoteusBusPart
    from driver_moteus.twin_bus import SharedTwinBus
    from driver_moteus.twin_wire import FirmwareTwinWire

    clock = VirtualClock()
    wires = [FirmwareTwinWire(MoteusServoTwin(MoteusConfig(), can_id, clock=clock), period_s=0.0,
                              board_uuid=uuid.UUID(int=can_id)) for can_id in CHANNELS.values()]
    transport = SharedTwinBus(wires, clock, period_s=PERIOD_S)
    kind = ChannelConfigBus if per_channel else MoteusBusPart
    return kind("arm_bus", CHANNELS, transport=transport, period_s=PERIOD_S, clock=clock.monotonic, read_only=False,
                max_effort_nm=0.5, max_velocity_rad_s=0.5)


def _channel_config_bus():
    from driver_moteus.bus_part import MoteusBusPart

    class ChannelConfigBus(MoteusBusPart):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            self.batches, self.per_channel = [], {}

        def configure_channels(self, changes):
            self.batches.append(dict(changes))
            for joint, change in changes.items():
                self.per_channel[joint] = change.max_effort
            return self.channel_settings()

        def channel_settings(self):
            caps = self.settings()
            return {joint: ServoConfig(max_effort=self.per_channel.get(joint, caps.max_effort),
                                       max_velocity=caps.max_velocity, watchdog_timeout=caps.watchdog_timeout)
                    for joint in self.channels}

    return ChannelConfigBus


ChannelConfigBus = _channel_config_bus() if importlib.util.find_spec("driver_moteus") else None


class Hold(lk.Component):
    command = lk.Out("control/ServoCommand")

    def forward(self):
        return ServoCommand(name=tuple(CHANNELS), position=np.zeros(len(CHANNELS)))


class Setter(lk.Component):
    """Writes j3's and j5's caps once, on its first step: two servos configured in one tick."""

    j3 = lk.Out("control/ServoConfig")
    j5 = lk.Out("control/ServoConfig")

    def activate(self):
        self.sent = False

    def forward(self):
        if self.sent:
            return None, None
        self.sent = True
        return ServoConfig(max_effort=0.3), ServoConfig(max_effort=0.2)


SEEN: list[dict] = []


class Reader(lk.Component):
    state = lk.In("control/ServoState", optional=True)
    dx = lk.In("std/DiagnosticRecord", optional=True)
    j3_config = lk.In("control/ServoConfig", optional=True)

    def forward(self, state, dx, j3_config):
        SEEN.append({"state": state, "dx": dx, "config": j3_config})


def cell(arm_bus):
    """The bus is named after the one local that holds it (the block form names a child by its variable)."""
    SEEN.clear()
    with lk.System("viewcell") as system:
        hold = Hold()
        arm_bus(set_state=hold.command)
        setter = Setter()
        arm_bus.j3(set_config=setter.j3)  # by address: the bus's j3__set_config
        arm_bus.j5(set_config=setter.j5)
        reader = Reader()
        reader(state=arm_bus.j1.current_state, dx=arm_bus.j1.diagnostics,
               j3_config=arm_bus.j3.current_config)
    deployment = lk.Deployment(system, realtime=False)
    for leaf in (hold, setter, arm_bus, reader):
        deployment.place(leaf, hz=1.0 / PERIOD_S)
    return system, deployment


def test_servos_wire_by_address_and_configs_land_in_one_batch():
    component = rc.ServoBusComponent(driver=bus_part(per_channel=True))
    assert component.j1.current_state == component.j1__current_state
    _, deployment = cell(component)
    deployment.start(until=(TICKS - 0.5) * PERIOD_S)
    deployment.stop()
    states = [row["state"] for row in SEEN if row["state"] is not None]
    assert states and all(tuple(state.name) == ("j1",) for state in states)
    records = [row["dx"] for row in SEEN if row["dx"] is not None]
    assert records and records[-1].path.endswith("arm_bus/j1"), records[-1].path
    batches = [{joint: change.max_effort for joint, change in batch.items()} for batch in component.driver.batches]
    assert batches == [{"j3": 0.3, "j5": 0.2}], "two servos written in one tick are ONE batch in the bus's one step"
    configs = [row["config"] for row in SEEN if row["config"] is not None]
    assert configs and configs[-1].max_effort == pytest.approx(0.3), configs[-1:]
    assert configs[-1].header.frame_id == "j3"


def test_describe_lists_every_servo_under_its_bus():
    component = rc.ServoBusComponent(driver=bus_part(per_channel=False))
    _, deployment = cell(component)
    views = deployment.describe()["components"]["viewcell.arm_bus"]["views"]
    assert list(views) == list(CHANNELS)
    assert views["j1"] == {"of": "viewcell.arm_bus", "kind": "ServoView",
                           "ports": {"current_state": "j1__current_state", "current_config": "j1__current_config",
                                     "diagnostics": "j1__diagnostics", "set_config": "j1__set_config"}}


def test_a_servo_cannot_be_placed_added_or_given_a_forward():
    component = rc.ServoBusComponent(driver=bus_part(per_channel=False))
    system, deployment = cell(component)
    with pytest.raises(TypeError, match=rf"viewcell\.arm_bus\.j1 is a view of viewcell\.arm_bus.*{HERE}:\d+"):
        deployment.place(component.j1, hz=100)
    with pytest.raises(TypeError, match=rf"runs inside its parent viewcell\.arm_bus.*{HERE}:\d+"):
        lk.System("other").add(component.j2, "servo")

    class SteppingServo(rc.ServoView):
        def forward(self):
            return None

    with pytest.raises(TypeError, match=rf"SteppingServo defines forward \({HERE}:\d+\).*runs inside its parent "):
        type("Bad", (rc.ServoBusComponent,), {"views": Views(SteppingServo, names=("j1",))})


def test_a_per_servo_config_on_a_bus_wide_driver_is_refused_with_its_reason():
    component = rc.ServoBusComponent(driver=bus_part(per_channel=False))
    out = component.update(j3__set_config=ServoConfig(max_effort=0.2))
    assert out.current_state is not None, "the bus keeps exchanging"
    assert "j3" in component.state.refusal and "configure_channels" in component.state.refusal, component.state.refusal
    assert component.driver.max_effort == pytest.approx(0.5), "a servo's config never changes the whole bus"
