"""`RobotComponent`: the like_keras component every component of the robotic system is, hardware or software.

    from robot_components import RobotComponent

    class Planner(RobotComponent):                 # software: a planner, a controller, a BT skill
        goal = lk.In("geometry/Pose")
        current_state = lk.Out("control/JointTrajectory")

        def step(self, inputs, publish):
            return {"current_state": self.plan(inputs["goal"])}, None     # (outputs, diagnostic finding)

Zach, 2026-12-10: "The standard component that everything needs to support though is like get/set state, get/set
config, out logs, dx, status, state, config, etc.. right so what does the standard component look like? its almost
like our RobotComponent(lk.Component) that becomnes the base class for all the components in our robotic system?";
and "all the components in the system wether hardware or software kinda look the same from the outside".

The standard ports, the same names on every robot component (only their message types differ):

    in   set_config       settings to apply (applied once)
    in   request          a get (get_state, get_config, get_status, get_diagnostics) or a utility    CommandRequest
    out  current_state    what it is now, every step (a part's reading, a planner's plan)
    out  current_config   its settings as they read back: first step, after a set_config, a utility or a get_config
    out  diagnostics      its health, computed by the component itself (dx)                         DiagnosticRecord
    out  status           its readiness, robot_msgs std.MODES: when it changes, or on get_status    str
    out  response         the answer to `request` ("done" or "refused")                             UserResponse
    and lk.Component's own facility ports `log`, `health` and `metrics`; `health` is derived from `diagnostics`.

An actuator part adds `set_state` (PartComponent's subclasses: a sensor's state is read, never set).

WHY these names: `state` and `config` are lk.Component's own members (`self.state` is what this component carries
between steps, `self.config` what it was built with) and like_keras refuses a port that shadows them, so the ports
say `current_`, the counterpart of `set_`. One `request` / `response` pair carries both the gets and the utilities,
so a new verb is never a new port.

WHY `health` follows `diagnostics` (2026-12-10, dispatcher): a system-wide health walk reads lk's `health` facility,
so a component whose diagnostics say error must never report health ok there. `_diagnose` is the one place both are
set, every step.

like_keras is a domain-free subsystem and depends on no robot_msgs; this package is where the robot domain meets it
(robot_msgs + like_keras, nothing else) — docs/peps/0002.

WHY `log` / `health` / `metrics` are still lk.Component's (2026-12-10): like_keras's bare Component declares them
today. Zach: "yes go fully domain owned get rid of facilities"; a later like_keras amendment (A75) removes them from
the bare Component, and RobotComponent then declares them itself under robotics names (diagnostics, dx).
"""

from __future__ import annotations

import dataclasses
import json
import time
from typing import TYPE_CHECKING, Any

from like_keras.component import Component, In, Out, path

if TYPE_CHECKING:
    from robot_msgs.interaction import CommandRequest, UserResponse
    from robot_msgs.std import DiagnosticRecord

WRITE_DRY_RUN = (1.0,)  # CommandRequest.args of a dry run (like_keras.part's convention, kept so both answer alike)

Finding = tuple[str, str, str]  # (level, code, message): one diagnostic rule's verdict; None is healthy

GETS = {"get_state": "current_state", "get_config": "current_config", "get_status": "status",
        "get_diagnostics": "diagnostics"}
"""The get verbs a `request` may carry, and the port each publishes this step (current_state and diagnostics publish
every step anyway, so their gets only answer "done")."""

STANDARD_INPUTS = ("set_config", "request")
ACTUATOR_INPUTS = ("set_state",)
STANDARD_OUTPUTS = ("current_state", "current_config", "diagnostics", "status", "response")
"""The ports every robot component has; an actuator part adds `set_state`. A type may add its own after these."""


class RobotComponent(Component):
    """The base of every component of the robotic system. A subclass types its ports and writes `step`; it may
    override the four hooks a part binds to its driver (`read_config`, `apply_config`, `read_status`, `run_utility`).
    A refusal is held in `state.refusal` and logged, never raised."""

    @dataclasses.dataclass(frozen=True)
    class Config:
        """What the component is built with (a part: its diagnostic thresholds, never the driver's settings)."""

        stale_steps: int = 3  # steps in a row with the same stamp: stale

    @dataclasses.dataclass
    class State:
        """What the component holds between steps (carried across a live replace, like_keras CONTRACT §15 A56)."""

        current_state: Any = None  # the last state it published
        current_config: Any = None  # the last settings read back
        diagnostics: Any = None  # the last DiagnosticRecord computed
        status: str = ""  # the last status
        refusal: str = ""  # this step's refused set_config or set_state, "" when none
        last_stamp: float | None = None
        unchanged_steps: int = 0

    set_config = In(object, optional=True, fresh=True)
    request = In("interaction/CommandRequest", optional=True, fresh=True)
    current_state = Out(object)
    current_config = Out(object)
    diagnostics = Out("std/DiagnosticRecord")
    # WHY a str, not a message: robot_msgs has no status message; its std.MODES are strings, and the same value is
    # diagnostics.mode (which the wire and the recorder carry). A wire-carried status is a robot_msgs proposal.
    status = Out(str)
    response = Out("interaction/UserResponse")

    # ------------------------------------------------------------------------------------------ hooks

    def step(self, inputs: dict[str, Any], publish: set[str], *,
             changed: bool) -> tuple[dict[str, Any], Finding | None, BaseException | None]:
        """One step's own work -> ({port: value}, `current_state` among them; a finding or None; the error that
        stopped it, or None). `publish` names the ports a get asked for; `changed` is True when config may have
        changed this step."""
        raise NotImplementedError(f"{type(self).__name__}.step")

    def read_config(self) -> Any:
        """Its settings now. A software component's are its Config."""
        return self.config

    def apply_config(self, changes: Any) -> Any:
        """Apply `changes`, return the settings as they read back; raise ValueError/TypeError to refuse."""
        raise ValueError(f"{type(self).__name__} takes no live set_config; rebuild it with its Config")

    def read_status(self) -> str:
        """robot_msgs std.MODES."""
        return "operational"

    def run_utility(self, name: str, *, dry_run: bool) -> Any:
        """Run a named utility (an object with name, ok, message, dry_run, values); KeyError when there is none."""
        raise KeyError(f"{type(self).__name__} has no utility {name!r}")

    def diagnostic_path(self) -> str:
        """`DiagnosticRecord.path`: this component's path (a part: its driver's name)."""
        return path(self)

    # ------------------------------------------------------------------------------------------ the step

    def activate(self) -> None:
        self.__dict__["_lk_said"] = None
        self.__dict__["_lk_started"] = time.monotonic()

    def forward(self, **inputs: Any) -> tuple[Any, ...]:
        self.state.refusal = ""
        publish: set[str] = set()
        request = inputs.get("request")
        response = self._answer(request, publish) if request is not None else None
        ran_utility = response is not None and "get" not in response.header.meta
        config = self._config_after(inputs.get("set_config"), due=ran_utility or "current_config" in publish)
        values, finding, error = self.step(inputs, publish, changed=ran_utility or config is not None)
        if values.get("current_state") is not None:
            self.state.current_state = values["current_state"]
        status = self._status(publish)
        values.update(current_config=config, status=status, response=response,
                      diagnostics=self._diagnose(finding, error))
        return tuple(values.get(name) for name in type(self)._lk_outs)

    # ------------------------------------------------------------------------------------------ shared pieces

    def _call(self, what: str, call: Any, *args: Any, refusal: bool = True) -> tuple[Any, BaseException | None]:
        """One call that may refuse. A refusal or fault is held in `state.refusal` (set_config, set_state) and logged
        once, never raised: the group keeps serving its other ports, and the diagnostics say what state it is in."""
        try:
            return call(*args), None
        except Exception as error:  # noqa: BLE001  WHY: one bad command must not deactivate the component's group
            said = f"{what} refused: {type(error).__name__}: {error}"
            if refusal:
                self.state.refusal = said
            if said != self.__dict__.get("_lk_said"):
                self.__dict__["_lk_said"] = said
                self.log.error(said)
            return None, error

    def _answer(self, request: CommandRequest, publish: set[str]) -> UserResponse:
        """A get -> the port it publishes this step; any other verb -> `run_utility`."""
        from robot_msgs.interaction import UserResponse
        from robot_msgs.std import Header

        verb = request.verb
        header = {"stamp": self.now(), "frame_id": self.diagnostic_path()}
        if verb in GETS:
            publish.add(GETS[verb])
            return UserResponse(header=Header(**header, meta={"get": GETS[verb]}), request_id=request.request_id,
                                status="done", text=f"{GETS[verb]} is published this step")
        try:
            result = self.run_utility(verb, dry_run=tuple(request.args[:1]) == WRITE_DRY_RUN)
        except (KeyError, ValueError, TypeError) as error:  # an unknown utility is a KeyError (the PEP 0005 part outside)
            reason = error.args[0] if error.args else type(error).__name__
            return UserResponse(header=Header(**header, meta={"utility": verb}), request_id=request.request_id,
                                status="refused", text=str(reason))
        meta = {"utility": result.name, "ok": json.dumps(result.ok), "dry_run": json.dumps(result.dry_run),
                **{f"value.{key}": json.dumps(value) for key, value in result.values.items()}}
        return UserResponse(header=Header(**header, meta=meta), request_id=request.request_id, status="done",
                            text=result.message)

    def _config_after(self, set_config: Any, *, due: bool) -> Any:
        """Apply a set_config; return the settings to publish (they may have changed), else None."""
        due = due or self.state.current_config is None
        if set_config is not None:
            back, error = self._call("set_config", self.apply_config, set_config)
            if error is None and back is not None:
                self.state.current_config = back
                return back
            due = True  # a refused set_config: publish what reads back now
        if not due:
            return None
        settings, _ = self._call("read_config", self.read_config, refusal=False)
        if settings is not None:
            self.state.current_config = settings
        return settings

    def _status(self, publish: set[str]) -> str | None:
        """The status; published when it changed or was asked for. A status that raises is offline."""
        status, error = self._call("status", self.read_status, refusal=False)
        status = "offline" if error is not None else status
        changed = status != self.state.status
        self.state.status = status
        return status if changed or "status" in publish else None

    def _unchanged(self, stamp: float | None) -> int:
        """Steps in a row the stamp has not moved (0 when it moved)."""
        if stamp is not None and stamp == self.state.last_stamp:
            self.state.unchanged_steps += 1
        else:
            self.state.unchanged_steps = 0
        self.state.last_stamp = stamp
        return self.state.unchanged_steps

    def _diagnose(self, finding: Finding | None, error: BaseException | None) -> DiagnosticRecord:
        """The diagnostics record, and lk's `health` set from it: the one place both are decided."""
        from robot_msgs.std import DiagnosticRecord, Header

        if error is not None:
            finding = "error", "ReadFailed", f"read() raised {type(error).__name__}: {error}"
        level, code, message = finding or ("ok", "", "")
        record = DiagnosticRecord(header=Header(stamp=self.now()), path=self.diagnostic_path(), level=level, code=code,
                                  message=message, mode=self.state.status or "offline",
                                  expected_period_s=float(self.period() or 1.0),
                                  uptime_s=max(0.0, time.monotonic() - self.__dict__["_lk_started"]))
        self.state.diagnostics = record
        self.health(level, code)
        return record


__all__ = ["ACTUATOR_INPUTS", "GETS", "STANDARD_INPUTS", "STANDARD_OUTPUTS", "Finding", "RobotComponent"]
