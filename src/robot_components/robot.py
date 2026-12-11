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
    in   control          enable (True, the default) / disable: disabled, it never commands its driver   bool
    out  current_state    what it is now, every step (a part's reading, a planner's plan)
    out  current_config   its settings as they read back: first step, after a set_config, a utility or a get_config
    out  diagnostics      its health, computed by the component itself (dx), ~1 Hz                  DiagnosticRecord
    out  status           its readiness, robot_msgs std.MODES: when it changes, or on get_status    str
    out  response         the answer to `request` ("done" or "refused")                             UserResponse
    out  log              every line `self.log` takes                                                LogRecord
    out  metrics          the runtime's numbers (steps, step times, input ages), about once a second  Metrics

`diagnostics`, `log` and `metrics` are monitor streams (`lk.Out(..., monitor=True)`): `lk top` and the attach socket's
monitor channel read them.

An actuator part adds `set_state` (PartComponent's subclasses: a sensor's state is read, never set).

WHY these names: `state` and `config` are lk.Component's own members (`self.state` is what this component carries
between steps, `self.config` what it was built with) and like_keras refuses a port that shadows them, so the ports
say `current_`, the counterpart of `set_`. One `request` / `response` pair carries both the gets and the utilities,
so a new verb is never a new port.

WHY `diagnostics` rolls up what like_keras's health facility did (like_keras CONTRACT §15 A75, which removed it;
A22's rule): a component whose step raised says error `Exception` for good; a logged error is `ErrorLogged` until a
report period with none; a stale input `InputStale`, skipped ticks `Overrun`, a warning `WarningLogged`. The worse of
that and the component's own record wins; a tie keeps the component's code, which says more. The runtime tells the
component through like_keras's hooks (`runtime_report`, `log_record`, `forward_raised`), which name no port;
`_diagnose` is the one place the published record is decided.

like_keras is a domain-free subsystem and depends on no robot_msgs; this package is where the robot domain meets it
(robot_msgs + like_keras, and robot_diagnostics, which stands on robot_msgs alone) — docs/peps/0002.

The inside of the cell (Zach's Sep 4 drawing, docs/explanation/cell.md), box by box:

    my_function()     `step` (a part: its driver's read, behind its Protocol)
    diagnostics()     `diagnose_now` on a slow cadence (`dx_due`, Config.dx_period_s, ~1 Hz); a part observes every
                      read into `state.dx_state` and diagnoses it with its Config.dx spec (robot_diagnostics)
    State Machine     robot_components.status.transition(previous, error, diagnostics level, control, driver status)
    (Bool) control    the `control` input, held in `state.control_enabled`

WHY RobotComponent declares `log` and `metrics` itself (like_keras CONTRACT §15 A75, 2026-12-10; docs/peps/0005): like_keras's
bare Component declares no port. Zach: "the base like keras Component shouldn't declare any ports by default in my view
that should be completely up to the domain. What I am suggesting is a RobotComponent that defines all of the standard
ports for the robotics domain"; "in robotics domain we call health like dx". So health is `diagnostics` here; `log` and
`metrics` stay because something real reads them (`lk top`, `lk send` hearing a refusal, the data recorder).
"""

from __future__ import annotations

import dataclasses
import json
import time
from typing import TYPE_CHECKING, Any

from like_keras.component import Component, In, Out, path

from robot_components.diagnostics import dx_due
from robot_components.status import transition

if TYPE_CHECKING:
    import logging

    from like_keras.component import RuntimeReport
    from robot_msgs.interaction import CommandRequest, UserResponse
    from robot_msgs.std import DiagnosticRecord, LogRecord

Finding = tuple[str, str, str]  # (level, code, message): a software step's own verdict; None is healthy

WRITE_DRY_RUN = (1.0,)  # CommandRequest.args of a dry run (robot_components.hardware's convention, kept so both answer alike)

GETS = {"get_state": "current_state", "get_config": "current_config", "get_status": "status",
        "get_diagnostics": "diagnostics"}
"""The get verbs a `request` may carry, and the port each publishes this step (current_state and diagnostics publish
every step anyway, so their gets only answer "done")."""

STANDARD_INPUTS = ("set_config", "request", "control")
ACTUATOR_INPUTS = ("set_state",)
STANDARD_OUTPUTS = ("current_state", "current_config", "diagnostics", "status", "response", "log", "metrics")
"""The ports every robot component has; an actuator part adds `set_state`. A type may add its own after these."""

SEVERITY = {"ok": 0, "unknown": 1, "warn": 2, "error": 3}  # what "the worse" of two levels means (like_keras A22)


def log_message(record: logging.LogRecord) -> LogRecord:
    """A stdlib log record (`self.log`'s) as a robot_msgs LogRecord: its path (the logger's name, the component's
    path), the step it was logged in, its level, its text; a coded event's code and args ride in header.meta."""
    from robot_msgs.std import Header, LogRecord

    meta = getattr(record, "lk_event_meta", None)
    return LogRecord(header=Header(stamp=record.created, meta=meta) if meta else Header(stamp=record.created),
                     path=record.name, tick=int(getattr(record, "lk_tick", 0)), level=record.levelno,
                     message=record.getMessage())


def runtime_condition(report: RuntimeReport) -> tuple[str, str, str] | None:
    """What the runtime saw this period, as (level, code, message), or None: like_keras's health facility's rule until
    A75, now the robot domain's (an exception, then a logged error, a stale input, skipped ticks, a warning)."""
    if report.error:
        return "error", "Exception", report.error
    if report.logged_error:
        return "error", "ErrorLogged", report.logged_error
    if report.stale_inputs:
        return "warn", "InputStale", f"stale: {', '.join(report.stale_inputs)}"
    if report.overruns:
        return "warn", "Overrun", f"{report.overruns} ticks skipped"
    if report.warning:
        return "warn", "WarningLogged", report.warning
    return None


class RobotComponent(Component):
    """The base of every component of the robotic system. A subclass types its ports and writes `step`; it may
    override the four hooks a part binds to its driver (`read_config`, `apply_config`, `read_status`, `run_utility`).
    A refusal is held in `state.refusal` and logged, never raised.

    `control` False disables it until a True arrives: it applies no set_config, set_state or utility (each is refused
    and held in `state.refusal` / answered "refused"), while reads, gets and diagnostics keep running, and the status
    says `maintenance`. A software subclass that commands something reads `self.state.control_enabled` itself."""

    @dataclasses.dataclass(frozen=True)
    class Config:
        """What the component is built with (a part: its diagnostic thresholds, never the driver's settings)."""

        # WHY ~1 Hz (Zach, 2026-12-10: "in a component callback on like 1 hz or something you almost trigger it to
        # like compute"; "you only need to compute when you are gonna publish"): every step saves the reading, cheap;
        # the diagnostics evaluate and publish this often. 0: every step.
        dx_period_s: float = 1.0

    @dataclasses.dataclass
    class State:
        """What the component holds between steps (carried across a live replace, like_keras CONTRACT §15 A56)."""

        current_state: Any = None  # the last state it published
        current_config: Any = None  # the last settings read back
        diagnostics: Any = None  # the last DiagnosticRecord computed
        status: str = ""  # the last status
        refusal: str = ""  # this step's refused set_config or set_state, "" when none
        control_enabled: bool = True  # the `control` input as last received (enabled until a False arrives)
        finding: Any = None  # the newest finding a software step returned (a part diagnoses its spec instead)
        diagnosed_at: float | None = None  # now() at the last diagnostics evaluation
        # WHY plain data in State (Zach, 2026-12-10: "it should emit it dx_state that you save in the state of the
        # component"): robot_diagnostics' observe() folds every read into it; it survives get/set state and JSON.
        dx_state: dict | None = None

    set_config = In(object, optional=True, fresh=True)
    request = In("interaction/CommandRequest", optional=True, fresh=True)
    # WHY the value is held in state (the drawing's "(Bool) control"): enable is a level, not an event; a component
    # whose disable was sent once stays disabled until it is enabled. Default True, so wiring without it is unchanged.
    control = In(bool, optional=True, fresh=True)
    current_state = Out(object)
    current_config = Out(object)
    diagnostics = Out("std/DiagnosticRecord", monitor=True)  # its health ("dx"), rolled up (see the module WHY)
    # WHY a str, not a message: robot_msgs has no status message; its std.MODES are strings, and the same value is
    # diagnostics.mode (which the wire and the recorder carry). A wire-carried status is a robot_msgs proposal.
    status = Out(str)
    response = Out("interaction/UserResponse")
    log = Out("std/LogRecord", monitor=True)  # `self.log` stands for it in wiring: reader(lines=arm.log)
    metrics = Out("std/Metrics", monitor=True)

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

    def dx_clock(self) -> float:
        """The clock the diagnostics' windows are measured on: now(), or wall time under eager `update()`.
        WHY (robot_diagnostics PEP 0002): eager now() is 0.0, and a 10 s window on a clock that never moves would never
        let a cleared condition age out."""
        now = self.now()
        return now if now > 0.0 else time.monotonic()

    def diagnose_now(self, now: float) -> DiagnosticRecord:
        """The diagnostics() box, called only when the diagnostics are due: the rollup record from what the component
        saved (its `mode` is set by the caller). A software component's is the newest finding its `step` returned; a
        part diagnoses its spec over `state.dx_state`."""
        from robot_msgs.std import DiagnosticRecord, Header

        level, code, message = self.state.finding or ("ok", "", "")
        return DiagnosticRecord(header=Header(stamp=now), path=self.diagnostic_path(), level=level, code=code,
                                message=message, mode="offline", expected_period_s=self._expected_period(),
                                uptime_s=self._uptime())

    # ------------------------------------------------------------------------------------------ the step

    def activate(self) -> None:
        self.__dict__["_lk_said"] = None
        self.__dict__["_lk_started"] = time.monotonic()
        self.__dict__["_rc_condition"] = None  # what the runtime saw, held until the next report (like_keras A75)
        self.__dict__["_rc_steps"] = -1.0  # the step count at the last report: a component that stopped stepping

    # ------------------------------------------------------------------------------------------ like_keras's hooks

    def log_record(self, record: logging.LogRecord) -> None:
        """Each line on `log`. An error counts in the diagnostics at once (A22: log.error sets error / ErrorLogged),
        until a report period with none. WHY a warning waits for the report: the facility counted warnings per period
        only, and a deliberate refusal said at warning (control disabled, docs/peps/0003) must not turn an eager
        `update()`'s diagnostics, which no report ever reaches, from ok to warn."""
        self.send("log", log_message(record))
        if record.levelno >= 40:  # logging.ERROR
            self._hold(("error", "ErrorLogged", record.getMessage()))

    def runtime_report(self, report: RuntimeReport) -> None:
        """About once a second: hold what the runtime saw for the next diagnostics; publish the metrics; and when the
        component no longer steps (its group stopped, or nothing reaches it), publish the diagnostics here."""
        from robot_msgs.std import Header, Metrics

        self.__dict__["_rc_condition"] = runtime_condition(report)
        self.send("metrics", Metrics(header=Header(stamp=report.now), path=report.path, names=tuple(report.numbers),
                                     values=[float(value) for value in report.numbers.values()]))
        steps = report.numbers.get("steps", 0.0)
        idle = steps == self.__dict__.get("_rc_steps")
        self.__dict__["_rc_steps"] = steps
        if report.mode == "operational" and (report.error or idle) and self.state.diagnostics is not None:
            self.send("diagnostics", self._rolled(self.state.diagnostics, stamp=report.now))

    def forward_raised(self, error: BaseException) -> None:
        """Its step raised: error `Exception` for good, published now (the group stops; no step will publish it)."""
        self.__dict__["_rc_condition"] = ("error", "Exception", f"{type(error).__name__}: {error}")
        record = self.state.diagnostics or self.diagnose_now(self.dx_clock())
        self.send("diagnostics", self._rolled(record, stamp=self.now()))

    def _hold(self, condition: tuple[str, str, str]) -> None:
        held = self.__dict__.get("_rc_condition")
        if held is None or held[1] != "Exception" and SEVERITY[condition[0]] >= SEVERITY[held[0]]:
            self.__dict__["_rc_condition"] = condition

    def _rolled(self, record: DiagnosticRecord, *, stamp: float | None = None) -> DiagnosticRecord:
        """`record` (the component's own) rolled up with what the runtime saw: the worse wins, a tie keeps the
        component's code, an Exception always wins (like_keras A22's rule, the robot domain's since A75)."""
        held = self.__dict__.get("_rc_condition")
        changes: dict[str, Any] = {} if stamp is None else {"header": dataclasses.replace(record.header, stamp=stamp)}
        if held is not None and (held[1] == "Exception" or SEVERITY[held[0]] > SEVERITY.get(record.level, 1)):
            changes.update(level=held[0], code=held[1], message=held[2])
            if held[1] == "InputStale":
                changes["stale_inputs"] = tuple(held[2].removeprefix("stale: ").split(", "))
        return dataclasses.replace(record, **changes) if changes else record

    def forward(self, **inputs: Any) -> tuple[Any, ...]:
        self.state.refusal = ""
        if inputs.get("control") is not None:
            self.state.control_enabled = bool(inputs["control"])
        publish: set[str] = set()
        request = inputs.get("request")
        response = self._answer(request, publish) if request is not None else None
        ran_utility = response is not None and "get" not in response.header.meta
        config = self._config_after(inputs.get("set_config"), due=ran_utility or "current_config" in publish)
        values, finding, error = self.step(inputs, publish, changed=ran_utility or config is not None)
        self.state.finding = finding
        if values.get("current_state") is not None:
            self.state.current_state = values["current_state"]
        due = dx_due(self.now(), self.state.diagnosed_at, self.config.dx_period_s) or "diagnostics" in publish
        record = self._evaluate(error) if due else None
        status = self._status(publish, error=error, level=record.level if due else self._held_level())
        if not due and status is not None:  # WHY: the record carries the mode, so a new status re-evaluates now
            record = self._evaluate(error)
        values.update(current_config=config, status=status, response=response,
                      diagnostics=self._diagnose(record) if record is not None else None)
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
        if not self.state.control_enabled:  # WHY dry runs too: one rule a person can hold, "disabled runs nothing"
            return UserResponse(header=Header(**header, meta={"utility": verb}), request_id=request.request_id,
                                status="refused", text=f"{verb} refused: control is disabled")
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
        if set_config is not None and not self.state.control_enabled:
            self._refuse("set_config")
            set_config, due = None, True  # publish what reads back now, as for any refused set_config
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

    def _refuse(self, what: str) -> None:
        """A command that arrived while control is disabled: held in `state.refusal`, logged once, not applied."""
        said = f"{what} refused: control is disabled"
        self.state.refusal = said
        if said != self.__dict__.get("_lk_said"):
            self.__dict__["_lk_said"] = said
            self.log.warning(said)

    def _held_level(self) -> str:
        return self.state.diagnostics.level if self.state.diagnostics is not None else "unknown"

    def _status(self, publish: set[str], *, error: BaseException | None, level: str) -> str | None:
        """The State Machine box's shell: feed `transition` and publish its status when it changed or was asked for."""
        driver_status, raised = self._call("status", self.read_status, refusal=False)
        status = transition(self.state.status, error=error is not None, diagnostics_level=level,
                            control_enabled=self.state.control_enabled,
                            driver_status=None if raised is not None else driver_status)
        changed = status != self.state.status
        self.state.status = status
        return status if changed or "status" in publish else None

    def _expected_period(self) -> float:
        return float(self.period() or 1.0)

    def _uptime(self) -> float:
        return max(0.0, time.monotonic() - self.__dict__["_lk_started"])

    def _evaluate(self, error: BaseException | None) -> DiagnosticRecord:
        """This evaluation's rollup record: the core's error if it raised (ReadFailed), else `diagnose_now`."""
        now = self.dx_clock()
        if error is None:
            return self.diagnose_now(now)
        from robot_msgs.std import DiagnosticRecord, Header

        return DiagnosticRecord(header=Header(stamp=now), path=self.diagnostic_path(), level="error",
                                code="ReadFailed", message=f"read() raised {type(error).__name__}: {error}",
                                mode="offline", expected_period_s=self._expected_period(), uptime_s=self._uptime())

    def _diagnose(self, record: DiagnosticRecord) -> DiagnosticRecord:
        """The published diagnostics record (with this step's status as its mode), rolled up with what the runtime saw
        (`_rolled`): the one place it is decided."""
        record = dataclasses.replace(record, mode=self.state.status or "offline")
        self.state.diagnosed_at = self.now()
        self.state.diagnostics = record  # the component's own record; what is published is rolled up with the runtime's
        return self._rolled(record)


__all__ = ["ACTUATOR_INPUTS", "GETS", "SEVERITY", "STANDARD_INPUTS", "STANDARD_OUTPUTS", "Finding", "RobotComponent",
           "log_message", "runtime_condition"]
