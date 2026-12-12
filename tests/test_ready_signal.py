"""ReadySignal: one cell's ready handshake on a line (robot_skills gate L1, "upstream/downstream ready signals answer";
its must-fail control "drop one cell's ready signal").

Held red: a cell whose own ready was never asserted, or whose downstream wire was dropped, must read not ready, and so
must every cell upstream of it.
"""

from __future__ import annotations

import dataclasses

import like_keras as lk
import pytest
from robot_msgs.control import SwitchState

from robot_components import ReadySignal
from robot_components.ready import line_ready

ON, OFF = SwitchState(name=("x",), on=True), SwitchState(name=("x",), on=False)


def test_alone_at_the_end_of_the_line_it_follows_its_own_ready():
    end = ReadySignal(end_of_line=True)
    assert end.update(local_ready=ON).ready.on is True
    assert end.update(local_ready=OFF).ready.on is False


def test_never_asserted_is_not_ready():
    assert ReadySignal(end_of_line=True).update().ready.on is False


def test_a_dropped_downstream_wire_is_not_ready():
    """Not at the end of the line and nothing heard from downstream: never ready (a silent wire is not a yes)."""
    assert ReadySignal().update(local_ready=ON).ready.on is False
    assert ReadySignal().update(local_ready=ON, downstream_ready=ON).ready.on is True
    assert ReadySignal().update(local_ready=ON, downstream_ready=OFF).ready.on is False


def test_ports_are_like_keras_ports():
    assert set(ReadySignal._lk_ins) == {"local_ready", "downstream_ready"}
    assert set(ReadySignal._lk_outs) == {"ready"}


@pytest.mark.parametrize("dropped, expected", [
    (None, {"up": True, "row": True, "baler": True}),
    ("baler", {"up": False, "row": False, "baler": False}),
    ("row", {"up": False, "row": False, "baler": True}),
])
def test_line_ready_chains_downstream_first(dropped, expected):
    local = {name: name != dropped for name in ("up", "row", "baler")}
    assert line_ready(("up", "row", "baler"), local) == expected


def test_on_a_deployment_the_upstream_cell_hears_the_downstream_one():
    """Three cells wired downstream to upstream in one like_keras Deployment; the last baler is never asserted."""

    class Asserted(lk.Component):
        """A cell controller's ready bit: on, or never asserted (None)."""

        ready = lk.Out("control/SwitchState")

        @dataclasses.dataclass(frozen=True)
        class Params:
            value: bool | None = True

        def forward(self):
            return None if self.params.value is None else SwitchState(name=("c",), on=self.params.value)

    rows = []

    class Rows:
        def open(self, *a, **k): pass
        def write(self, topic, value, stamp, *a, **k): rows.append((topic, value))
        def frame(self, *a, **k): pass
        def close(self): pass

    from like_keras.data_recorder import DataRecorder

    for baler_asserted, want in ((True, True), (None, False)):
        rows.clear()
        with lk.System("line") as line:
            sources = {n: line.add(Asserted(value=v), f"{n}_controller") for n, v in
                       (("up", True), ("row", True), ("baler", baler_asserted))}
            baler = line.add(ReadySignal(end_of_line=True), "baler", local_ready=sources["baler"].o.ready)
            row = line.add(ReadySignal(), "row", local_ready=sources["row"].o.ready, downstream_ready=baler.o.ready)
            up = line.add(ReadySignal(), "up", local_ready=sources["up"].o.ready, downstream_ready=row.o.ready)
        deployment = lk.Deployment(line, realtime=False, recorder=DataRecorder(Rows()))
        for component in (*sources.values(), baler, row, up):
            deployment.place(component, hz=10.0)
        deployment.start(until=0.5)
        deployment.stop()
        last = {topic.split(".")[-2]: value.on for topic, value in rows if topic.endswith(".ready")}
        assert last["up"] is want and last["row"] is want and last["baler"] is want, (baler_asserted, last)
