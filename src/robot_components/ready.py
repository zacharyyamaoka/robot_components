"""`ReadySignal`: one cell's ready handshake on a line, as like_keras ports (robot_skills gate L1, "every cell/line of
record present and handshaking": "upstream/downstream ready signals answer"; must-fail control "drop one cell's ready
signal").

    from robot_components import ReadySignal

    with lk.System("sorting_line") as line:
        baler = line.add(ReadySignal(end_of_line=True), "baler", local_ready=baler_plc.o.ready)
        row = line.add(ReadySignal(), "sorting_row", local_ready=row_pc.o.ready, downstream_ready=baler.o.ready)
        up = line.add(ReadySignal(), "staircase_up", local_ready=lift_plc.o.ready, downstream_ready=row.o.ready)

A cell is ready to take material when it says so itself (`local_ready`, from its own controller: a PLC's ready bit, a
cell computer's status) AND the cell it feeds is ready (`downstream_ready`, that cell's `ready`), so a stopped cell holds
everything upstream of it (gate L6's "upstream holds"). WHY a missing input reads not ready: a signal never asserted, or
a dropped wire, is not a yes; only the last cell of a line (`end_of_line`) has no downstream to hear.

WHY the ports carry robot_msgs' SwitchState (`on` = ready), not a bare bool: a bool is no message, so the data recorder
never hears it and no transport between processes carries it; a ready line is a digital signal and SwitchState is
robot_msgs' digital state (name, on, header). A dedicated message when a second consumer needs more than on/off.

WHY its own small component and not a port on every part (2026-12-11, North Shore M1): readiness is the cell's, not a
device's; a part already says its own readiness in `status` (std.MODES). The cell's controller turns those into one bool.
"""

from __future__ import annotations

import dataclasses
from collections.abc import Mapping, Sequence

from like_keras.component import Component, In, Out
from robot_msgs.control import SwitchState
from robot_msgs.std import Header


def asserted(signal) -> bool:
    """True only for a SwitchState (or bool) that says on; None (never asserted, a dropped wire) is False."""
    if isinstance(signal, bool):
        return signal
    on = getattr(signal, "on", None)
    if isinstance(on, (tuple, list)):
        on = on[0] if on else None
    return on is not None and not isinstance(on, str) and bool(on)


class ReadySignal(Component):
    """One cell's ready: its own AND its downstream's. A missing input is False."""

    local_ready = In("control/SwitchState", optional=True)  # the cell itself can take material (its controller says so)
    downstream_ready = In("control/SwitchState", optional=True)  # the next cell's `ready`; unwired only at line end
    ready = Out("control/SwitchState")  # this cell can take material now (`on`)

    @dataclasses.dataclass(frozen=True)
    class Params:
        end_of_line: bool = False  # True: nothing downstream to hear (the last cell, e.g. the baler)

    def forward(self, local_ready=None, downstream_ready=None):
        downstream = True if self.params.end_of_line else asserted(downstream_ready)
        on = asserted(local_ready) and downstream
        return SwitchState(name=(self._lk.name or "ready",), on=on, header=Header(stamp=self.now(), frame_id="ready"))


def line_ready(order: Sequence[str], local: Mapping[str, bool | None]) -> dict[str, bool]:
    """Each cell's `ready` for a line in flow order (upstream first), as the wired ReadySignals settle: the plain
    function the component chain computes, for a script or a test."""
    out: dict[str, bool] = {}
    downstream: bool | None = True
    for name in reversed(order):
        out[name] = local.get(name) is True and downstream is True
        downstream = out[name]
    return {name: out[name] for name in order}


__all__ = ["ReadySignal", "asserted", "line_ready"]
