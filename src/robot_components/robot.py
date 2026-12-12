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

    in   set_config       config to apply (applied once): its None fields mean "leave as is"; header.meta may say
                          {"atomic": "false"} (field by field), {"dry_run": "true"} (validate only), {"request_id": ...}
    in   request          a get (get_state, get_config, get_status, get_diagnostics) or a utility    CommandRequest
    in   control          enable (True, the default) / disable: disabled, it never commands its driver   bool
    out  current_state    what it is now, every step (a part's reading, a planner's plan)
    out  current_config   its config as it reads back (what is in effect): first step, after a set_config, a utility or a
                          get_config; header.meta["apply"] = each field's tier (live / restart / fixed), ["generation"]
    out  diagnostics      its health, computed by the component itself (dx), ~1 Hz                  DiagnosticRecord
    out  lifecycle        like_keras A88's lifecycle word (robot_msgs Lifecycle), when it changes   str
    out  mode             its readiness, the box its machine sits in (robot_msgs Mode), on change    str
    out  activity         what it is doing (set_activity): Activity word + code + message, on change ActivityStatus
                          (the three for machines, each on change or on get_status; dx is for people: PEP 0010)
    out  response         the answer to `request` or to a set_config ("done" or "refused"; a set_config's per-field
                          outcomes and generation in header.meta)                                    UserResponse
    out  log              every line `self.log` takes                                                LogRecord
    out  metrics          the runtime's numbers (steps, step times, input ages), about once a second  Metrics

The set_config contract (2026-12-11, docs/peps/0006). Zach: "all configuration settings ... you should basically be able
to set at any time"; "it shouldn't affect the other components at all ... very decentralized"; "give the option that we
can set one or many configurations ... whether it's like atomic ... of course we want feedback"; "the component should
probably say which ... configurations ... can be tuned live versus require the component to stop ... show that as ...
metadata". So: a set_config names one field or many (None = leave as is); it applies atomically unless its
header.meta says {"atomic": "false"}; {"dry_run": "true"} only validates; `response` answers it field by field in request
order (applied / restarted / unchanged / refused + reason; a dry run answers in the same words with dry_run true, as
like_keras' ConfigUpdate does) with the generation (a count of applied changes); `current_config` then publishes what
is in effect, with each field's tier (`live`: applied while running; `restart`: the component restarts only its own
driver or stream; `fixed`: rebuild it). A refusal never raises.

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

from like_keras import config as _lk_config
from like_keras.component import Component, In, Out, path
from like_keras.config import ConfigRow, ConfigUpdate, live
from robot_msgs.std import Activity, Mode

import inspect as _inspect

if "retain" not in _inspect.signature(Out.__init__).parameters:
    # WHY a clear refusal, not a TypeError at a class body: every config output is Out(T, retain=1) (see below)
    raise ImportError("robot_components needs like_keras with retained Outs (CONTRACT §15 A99, like_keras 360aac5 on "
                      "main): update the like_keras this environment imports")

from robot_components.diagnostics import dx_due
from robot_components.reporting import SEVERITY, log_message, metrics_message, period_of, runtime_condition

if TYPE_CHECKING:
    import logging

    from like_keras.component import RuntimeReport
    from robot_msgs.interaction import CommandRequest, UserResponse
    from robot_msgs.std import DiagnosticRecord

Finding = tuple[str, str, str]  # (level, code, message): a software step's own verdict; None is healthy

TIERS = _lk_config.TIERS  # ("live", "restart", "fixed"): like_keras's words (A80), never a copy
"""How a config field takes a change: while running; by restarting only this component's own driver or stream (nothing
else pauses); or not at all (rebuild / redeploy the component)."""

CONTROL_META = ("atomic", "dry_run", "request_id", "apply", "generation")
"""set_config header.meta keys that steer the set itself and never reach the driver (`apply` and `generation` are what a
read back carries, so a published current_config sent back as a set_config is a plain set)."""

OUTCOMES = _lk_config.OUTCOMES  # applied / restarted / refused / unchanged: like_keras's ConfigRow words (A80)
"""A set_config field's outcome in `response.header.meta["outcomes"]` ([[field, outcome, reason], ...]). A dry run uses the
same words for what would happen and says `dry_run` true beside them.

WHY no would_apply / would_restart (2026-12-11): like_keras is the core, and its ConfigUpdate (CONTRACT A80) answers a dry
run with applied / restarted rows and a dry_run flag; one vocabulary for both."""

WRITE_DRY_RUN = (1.0,)  # CommandRequest.args of a dry run (robot_components.hardware's convention, kept so both answer alike)

GETS = {"get_state": "current_state", "get_config": "current_config", "get_status": "lifecycle,mode,activity",
        "get_diagnostics": "diagnostics"}
"""The get verbs a `request` may carry, and the port each publishes this step (current_state and diagnostics publish
every step anyway, so their gets only answer "done")."""

STANDARD_INPUTS = ("set_config", "request", "control")
ACTUATOR_INPUTS = ("set_state",)
STANDARD_OUTPUTS = ("current_state", "current_config", "diagnostics", "lifecycle", "mode", "activity", "response", "log",
                    "metrics")
"""The ports every robot component has; an actuator part adds `set_state`. A type may add its own after these."""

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
        dx_period_s: float = live(1.0)  # read every step by dx_due
        # WHY declared here, in DESCRIBE's shape (RobotDx device-pages contract v1, lane C, 2026-12-11): every robot
        # component's sheet carries `params.utilities` = [[name, title, summary, side_effect], ...], the key and shape
        # robot_components.hardware's generated wrapper publishes (PartParams.utilities), so RobotDx reads one list for
        # every part type. A software component declares its own here; a part publishes its driver's live list.
        utilities: tuple[tuple[str, str, str, str], ...] = live(())  # read when a sheet or a utility asks

    @dataclasses.dataclass
    class State:
        """What the component holds between steps (carried across a live replace, like_keras CONTRACT §15 A56)."""

        current_state: Any = None  # the last state it published
        current_config: Any = None  # the last config read back (what is in effect)
        config_generation: int = 0  # how many set_configs changed something (applied or restarted)
        diagnostics: Any = None  # the last DiagnosticRecord computed
        status: str = ""  # the last status (the std.MODES box sm_state sits in)
        # WHY kept here (Zach, 2026-12-11: "the robot component would hold the state machine state basically in a
        # thing. We can call it like SM state"): the machine is pure, so its whole memory is this one string.
        sm_state: str = ""  # the state machine's state (robot_state_machine machines/<type>.scxml), e.g. "faulted"; "" before the first step
        # the inner level, inside operational (the `activity` port, an ActivityStatus): idle / running / succeeded / failed, plus the
        # component's own detail, a dotted code ("homing.j2"), a sentence and key values
        activity: str = "idle"  # an Activity's word (plain str: State goes to JSON)
        activity_code: str = ""
        activity_message: str = ""
        activity_values: dict = dataclasses.field(default_factory=dict)
        # what each of the three machine ports last sent (lazy: send only when it differs); "" = never sent
        sent_lifecycle: str = ""
        sent_mode: str = ""
        sent_activity: str = ""  # the ActivityStatus's word, code, message and values, as JSON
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
    # WHY retained (like_keras A99, 2026-12-12 end-to-end lane): current_config is sent on the first step and after a
    # change only, so a reader that came later (`lk echo --once`, RobotDx, a Foxglove layout) got nothing, ever. Every
    # config / description output in this package is retained; streaming state never is (a late reader waits a step).
    current_config = Out(object, retain=1)
    diagnostics = Out("std/DiagnosticRecord", monitor=True)  # its health ("dx"), rolled up (see the module WHY)
    # WHY three ports, not PEP 0009's one ComponentStatus (Zach, 2026-12-12, PEP 0010: "other machines reach that.
    # wheres no other machines should be reading the diagonsitics which are design for humans ... ok lifecycle, mode,
    # activity, dx each get their own port"): machines read these; people read `diagnostics` (dx). Lifecycle and mode
    # are one word each (robot_msgs Lifecycle / Mode values), activity carries its detail.
    lifecycle = Out(str)
    mode = Out(str)
    activity = Out("std/ActivityStatus")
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

    def __getattr__(self, name: str):
        # WHY (PEP 0013, port API v1): an alias of a port (`servo.dx`, `part.read`) is the same port, so code written
        # against either name wires. Only names absent from the class reach here, so no member is shadowed.
        if not name.startswith("_"):
            from robot_components.api import resolve
            port = resolve(name, type(self)._lk_ports)
            if port is not None and port != name:
                return getattr(self, port)
        return super().__getattr__(name)

    def read_config(self) -> Any:
        """Its config now. A software component's is its Config."""
        return self.config

    def apply_config(self, changes: Any) -> Any:
        """Apply `changes` (only the fields to change are set; the rest None), return the config as it reads back; raise
        ValueError/TypeError to refuse, and then nothing may have changed (the atomic promise)."""
        raise ValueError(f"{type(self).__name__} takes no live set_config; rebuild it with its Config")

    def config_tiers(self, config: Any) -> dict[str, str]:
        """{field: "live" | "restart" | "fixed"} for the fields of `config` (its read back). Declared by the config itself
        when its header.meta carries "apply" (a driver's own declaration), else `default_tier` per field."""
        declared = _declared_tiers(config)
        if declared is not None:
            return declared
        return {name: self.default_tier(name) for name, value in _fields(config) if self._tiered(name, value)}

    def default_tier(self, name: str) -> str:
        """A field's tier when nothing declares it: "live" when this class applies config itself (overrides
        apply_config), else "fixed" (RobotComponent's apply_config refuses every live change)."""
        return "live" if type(self).apply_config is not RobotComponent.apply_config else "fixed"

    def _tiered(self, name: str, value: Any) -> bool:
        """Whether a field gets a tier: every field of a software component's config (None may be a real value there)."""
        return True

    def field_problem(self, name: str, value: Any, current: Any, tier: str | None) -> str:
        """Why a set_config may not change `name` to `value` (`current` the value in effect), "" when it may: the
        component-side check a dry run gives and every set runs before it reaches the driver."""
        if tier == "fixed":
            return (f"{name} is fixed: {type(self).__name__} takes no live set_config for it; rebuild or redeploy it "
                    "with its Config")
        return ""

    def read_status(self) -> str:
        """robot_msgs std.MODES."""
        return "operational"

    machine: str = "part.scxml"
    """The component's state machine: a standard machine of robot_state_machine (State API v1, its PEP 0003) by file
    name, or a path. A type names its own."""

    def machine_inputs(self) -> dict[str, Any]:
        """The type's own context for its machine, beyond the part inputs (error, diagnostics, control, driver
        status) every machine reads: e.g. a servo's fault code. Read from what the component already holds."""
        return {}

    def set_activity(self, activity: Activity, code: str = "", message: str = "", **values: Any) -> None:
        """Say what the component is doing inside operational, a robot_msgs `Activity`: ``Activity.IDLE``,
        ``RUNNING``, ``SUCCEEDED`` or ``FAILED`` (BehaviorTree.CPP's NodeStatus), with its own detail: a dotted code
        (``"homing.j2"``), one sentence and key values. Published on the `activity` port at the end of this step, only
        if any of it changed::

            self.set_activity(Activity.RUNNING, "homing.j2", "homing J2, 3 of 5", joint="j2")

        A utility the component runs sets it for you (``SUCCEEDED`` / ``FAILED``, code = the utility's name)."""
        try:  # WHY Activity(...): the enum names every legal word, a typo is refused here (the plain word still works)
            activity = Activity(activity)
        except ValueError:
            raise ValueError(f"activity must be an Activity ({', '.join(a.value for a in Activity)}), got "
                             f"{activity!r}") from None
        self.state.activity, self.state.activity_code, self.state.activity_message = activity.value, code, message
        self.state.activity_values = {str(key): str(value) for key, value in values.items()}

    def run_utility(self, name: str, *, dry_run: bool) -> Any:
        """Run a named utility (an object with name, ok, message, dry_run, values); KeyError when there is none."""
        raise KeyError(f"{type(self).__name__} has no utility {name!r}")

    def utility_rows(self) -> tuple[tuple[str, str, str, str], ...]:
        """The utilities it offers as (name, title, summary, side_effect) rows. A software component's are its Config's."""
        return tuple(tuple(row) for row in self.config.utilities)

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

    def _lk_params(self) -> dict[str, Any]:
        """Its params as DESCRIBE shows them, `utilities` as the live rows (`utility_rows`). WHY lists, not tuples: the
        sheet is JSON, and like_keras' rebuild check compares a params dict with its JSON round trip."""
        params = super()._lk_params()
        params["utilities"] = [list(row) for row in self.utility_rows()]
        return params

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
        self.__dict__["_rc_condition"] = runtime_condition(report, period_of(self))
        self.send("metrics", metrics_message(report))
        steps = report.numbers.get("steps", 0.0)
        idle = steps == self.__dict__.get("_rc_steps")
        self.__dict__["_rc_steps"] = steps
        lifecycle = getattr(report, "lifecycle", "active")
        if lifecycle != "active":
            # WHY here (like_keras A88): forward does not run while a component is not active, but runtime_report still
            # comes about once a second, so the machine steps here on the lifecycle row alone (it outranks every other
            # row) and the 1 Hz record keeps the heartbeat, in the machine's mode, not the runtime's.
            for port, value in self._advance(self._machine_inputs(lifecycle=lifecycle), publish=set()).items():
                self.send(port, value)
            if self.state.diagnostics is not None:  # rolled up as ever: an Exception held stays the answer
                self.state.diagnostics = dataclasses.replace(self.state.diagnostics, mode=self.state.status)
                self.send("diagnostics", self._rolled(self.state.diagnostics, stamp=report.now))
        elif report.mode == "operational" and (report.error or idle) and self.state.diagnostics is not None:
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
        config, answered = self._config_after(inputs.get("set_config"), due=ran_utility or "current_config" in publish)
        if answered is not None:
            if response is None:
                response = answered
            else:  # WHY send now: a request and a set_config in one step each get their answer, never one dropped
                self.send("response", answered)
        values, finding, error = self.step(inputs, publish, changed=ran_utility or config is not None)
        self.state.finding = finding
        if values.get("current_state") is not None:
            self.state.current_state = values["current_state"]
        due = dx_due(self.now(), self.state.diagnosed_at, self.config.dx_period_s) or "diagnostics" in publish
        record = self._evaluate(error) if due else None
        machine_outs = self._status(publish, error=error, level=record.level if due else self._held_level())
        if not due and machine_outs.get("mode") is not None:  # WHY: dx carries the mode for people: re-evaluate now
            record = self._evaluate(error)
        values.update(machine_outs)
        values.update(current_config=config, response=response,
                      diagnostics=self._diagnose(record) if record is not None else None)
        return tuple(values.get(name) for name in type(self)._lk_outs)

    # ------------------------------------------------------------------------------------------ shared pieces

    def _call(self, what: str, call: Any, *args: Any, refusal: bool = True,
              log_level: str = "error") -> tuple[Any, BaseException | None]:
        """One call that may refuse. A refusal or fault is held in `state.refusal` (set_config, set_state) and logged
        once, never raised: the group keeps serving its other ports, and the diagnostics say what state it is in."""
        try:
            return call(*args), None
        except Exception as error:
            said = f"{what} refused: {type(error).__name__}: {error}"
            if refusal:
                self.state.refusal = said
            if said != self.__dict__.get("_lk_said"):
                self.__dict__["_lk_said"] = said
                # WHY a refused set_config logs a warning (2026-12-11): it is answered on `response` field by field; a
                # bad request is the sender's mistake, not a fault of this component (an error would turn its dx red)
                getattr(self.log, log_level)(said)
            return None, error

    def _answer(self, request: CommandRequest, publish: set[str]) -> UserResponse:
        """A get -> the port it publishes this step; any other verb -> `run_utility`."""
        from robot_msgs.interaction import UserResponse
        from robot_msgs.std import Header

        verb = request.verb
        header = {"stamp": self.now(), "frame_id": self.diagnostic_path()}
        if verb in GETS:
            publish.update(GETS[verb].split(","))
            meta = {"get": GETS[verb]}
            if verb == "get_config":  # WHY here too: a caller asks "what may I change live?" and reads one answer
                config = self.state.current_config
                if config is None:
                    config, _ = self._call("read_config", self.read_config, refusal=False)
                meta.update(apply=json.dumps(self.config_tiers(config)), generation=str(self.state.config_generation))
            return UserResponse(header=Header(**header, meta=meta), request_id=request.request_id,
                                status="done", text=f"{GETS[verb]} is published this step")
        if not self.state.control_enabled:  # WHY dry runs too: one rule a person can hold, "disabled runs nothing"
            return UserResponse(header=Header(**header, meta={"utility": verb}), request_id=request.request_id,
                                status="refused", text=f"{verb} refused: control is disabled")
        try:
            result = self.run_utility(verb, dry_run=tuple(request.args[:1]) == WRITE_DRY_RUN)
        except (KeyError, ValueError, TypeError) as error:  # an unknown utility is a KeyError (the PEP 0005 part outside)
            reason = error.args[0] if error.args else type(error).__name__
            if not isinstance(error, KeyError):  # WHY: an unknown name ran nothing; a utility that raised did fail
                self.set_activity(Activity.FAILED, _activity_code(verb), str(reason))
            return UserResponse(header=Header(**header, meta={"utility": verb}), request_id=request.request_id,
                                status="refused", text=str(reason))
        if not result.dry_run:  # WHY: a dry run did nothing, so the component is still doing what it was
            self.set_activity(Activity.SUCCEEDED if result.ok else Activity.FAILED, _activity_code(result.name),
                              result.message,
                              **{key: json.dumps(value) for key, value in result.values.items()})
        meta = {"utility": result.name, "ok": json.dumps(result.ok), "dry_run": json.dumps(result.dry_run),
                **{f"value.{key}": json.dumps(value) for key, value in result.values.items()}}
        return UserResponse(header=Header(**header, meta=meta), request_id=request.request_id, status="done",
                            text=result.message)

    def _config_after(self, set_config: Any, *, due: bool) -> tuple[Any, Any]:
        """Apply a set_config; return (the config to publish, stamped with its tiers and generation, or None; the
        set_config's UserResponse, or None)."""
        if set_config is not None:
            config, answer = self._set_config(set_config)
            return self._stamped(config), answer
        if not (due or self.state.current_config is None):
            return None, None
        config, _ = self._call("read_config", self.read_config, refusal=False)
        if config is not None:
            self.state.current_config = config
        return self._stamped(config), None

    def _set_config(self, message: Any) -> tuple[Any, Any]:
        """One set_config, start to finish: check each field, apply (atomically, field by field, or not at all for a dry
        run), read back what is in effect, answer per field. Never raises."""
        if not dataclasses.is_dataclass(message) or isinstance(message, type):
            # WHY straight to the hook: there are no fields to answer for; the driver says what is wrong (a TypeError
            # for a value that is not its config, robot_drivers' conformance), held and logged as every refusal is
            back, error = self._call("set_config", self.apply_config, message, log_level="warning")
            if error is None and back is not None:
                self.state.config_generation += 1
                self.state.current_config = back
            else:
                back, _ = self._call("read_config", self.read_config, refusal=False)
                self.state.current_config = back if back is not None else self.state.current_config
            reason = "" if error is None else f"{type(error).__name__}: {error}"
            update = ConfigUpdate(self.diagnostic_path(), (ConfigRow("(value)", "refused" if error else "applied",
                                                                     reason),),
                                  self.state.current_config, self.state.config_generation, False, True)
            self.__dict__["_rc_config_update"] = update
            return self.state.current_config, self._config_answer({}, update, atomic=True)
        meta = dict(getattr(getattr(message, "header", None), "meta", None) or {})
        atomic = meta.get("atomic", "true").strip().lower() not in ("false", "0", "no")
        dry_run = meta.get("dry_run", "false").strip().lower() in ("true", "1", "yes")
        before = self.state.current_config
        if before is None:
            before, _ = self._call("read_config", self.read_config, refusal=False)
        asked = {name: value for name, value in _fields(message) if value is not None}
        if not self.state.control_enabled:
            self._refuse("set_config")
            rows = [ConfigRow(name, "refused", "control is disabled") for name in asked]
        else:
            # WHY like_keras's judge (like_keras A97, docs/peps/0012): one field-by-field verdict for every config path
            # (unknown / unchanged / wrong type / this component's own problem / fixed), the same words as
            # like_keras.system.set_config; what stays here is the driver: it applies, and it may still refuse
            rows = _lk_config.check_fields(
                before, asked, self._judged_tiers(before), active=True, running=True,
                same=lambda value, now: now is not None and _same(now, value),
                problem=lambda name, value, now, tier: self.field_problem(name, value, now, tier))
        if not asked and self.state.control_enabled:
            # WHY refused (robot_drivers' conformance: "configure() of an empty change must refuse"): it names nothing
            self.state.refusal = "set_config refused: it names nothing to change (every field is None)"
            self.log.warning(self.state.refusal)
        back = None
        pending = [row.field for row in rows if row.outcome in ("applied", "restarted")]
        if pending and not dry_run and atomic and any(row.outcome == "refused" for row in rows):
            # WHY nothing is sent: atomic means all or none, and a field is already refused
            rows = _lk_config.all_or_none(rows)
        elif pending and not dry_run:
            # WHY a dry run stops before this (and is not all-or-none): it asks "which of these may I set?", so every
            # field keeps its own verdict (the frozen contract, tests/test_set_config_contract.py)
            passthrough = {key: value for key, value in meta.items() if key not in CONTROL_META}
            groups = [pending] if atomic else [[name] for name in pending]
            for group in groups:
                change = _message_like(message, {name: asked[name] for name in group}, passthrough)
                result, error = (None, None)
                if change is None:
                    error = TypeError(f"cannot build a {type(message).__name__} with only {group} set")
                else:
                    result, error = self._call("set_config", self.apply_config, change, log_level="warning")
                if error is None:
                    back = result if result is not None else back
                    continue
                # the driver refused: the fields its reason names (else the whole group), the rest by the atomic rule
                reason = error.args[0] if error.args and isinstance(error.args[0], str) else str(error)
                named = [name for name in group if name in reason] or group
                rows = [ConfigRow(row.field, "refused", reason) if row.field in named else row for row in rows]
                if atomic:
                    rows = _lk_config.all_or_none(rows, named)
        if not dry_run and _lk_config.changed_fields(rows):
            self.state.config_generation += 1
        if back is None or not atomic or any(row.outcome == "refused" for row in rows):
            back, _ = self._call("read_config", self.read_config, refusal=False)  # what is in effect now
        if back is not None:
            self.state.current_config = back
        failed = [f"{row.field}: {row.reason}" for row in rows if row.outcome == "refused"]
        if failed and not self.state.refusal:  # held for the step, as every refusal is (docs/peps/0003)
            self.state.refusal = "set_config refused: " + "; ".join(failed)
        update = ConfigUpdate(self.diagnostic_path(), tuple(rows), self.state.current_config,
                              self.state.config_generation, dry_run, not dry_run)
        self.__dict__["_rc_config_update"] = update
        return self.state.current_config, self._config_answer(meta, update, atomic=atomic)

    @property
    def last_config_update(self) -> ConfigUpdate | None:
        """The last set_config's answer as like_keras's own ConfigUpdate (rows, generation, the config in effect, dry
        run, landed): what `response` says in header.meta, as a value; None before the first set_config."""
        return self.__dict__.get("_rc_config_update")

    def _judged_tiers(self, config: Any) -> dict[str, str]:
        """The tiers a change is judged by: those `config_tiers` publishes, and for a field the driver supports that
        its declaration leaves out, the default (as before: such a field went to the driver, never refused as unknown)."""
        defaults = {name: self.default_tier(name) for name, value in _fields(config) if self._tiered(name, value)}
        return {**defaults, **self.config_tiers(config)}

    def _config_answer(self, meta: dict[str, str], update: ConfigUpdate, *, atomic: bool) -> Any:
        """The set_config's UserResponse, said from its ConfigUpdate: "refused" when a field was refused and none
        changed (or would change: a dry run), so an atomic set that did not happen reads refused even beside a field
        already in effect; else "done"."""
        from robot_msgs.interaction import UserResponse
        from robot_msgs.std import Header

        self.__dict__["_rc_sets"] = self.__dict__.get("_rc_sets", 0) + 1
        request_id = meta.get("request_id") or f"set_config/{self.__dict__['_rc_sets']}"
        rows = [[row.field, row.outcome, row.reason] for row in update.rows]
        status = "refused" if not update.ok and not _lk_config.changed_fields(list(update.rows)) else "done"
        text = "; ".join(f"{name} {kind}" + (f": {reason}" if reason else "") for name, kind, reason in rows)
        if update.dry_run:
            text = f"dry run, nothing applied: {text}"
        header = Header(stamp=self.now(), frame_id=self.diagnostic_path(),
                        meta={"set_config": "true", "outcomes": json.dumps(rows), "atomic": json.dumps(atomic),
                              "dry_run": json.dumps(update.dry_run), "generation": str(update.generation),
                              "apply": json.dumps(self.config_tiers(update.config))})
        return UserResponse(header=header, request_id=request_id, status=status, text=text or "nothing to set")

    def _stamped(self, config: Any) -> Any:
        """`config` with its tiers and the generation in header.meta (a config without a header goes as it is)."""
        header = getattr(config, "header", None)
        if header is None or not dataclasses.is_dataclass(config) or not hasattr(header, "meta"):
            return config
        meta = {**dict(header.meta), "apply": json.dumps(self.config_tiers(config)),
                "generation": str(self.state.config_generation)}
        try:
            return dataclasses.replace(config, header=dataclasses.replace(header, meta=meta))
        except (TypeError, ValueError):
            return config

    def _refuse(self, what: str) -> None:
        """A command that arrived while control is disabled: held in `state.refusal`, logged once, not applied."""
        said = f"{what} refused: control is disabled"
        self.state.refusal = said
        if said != self.__dict__.get("_lk_said"):
            self.__dict__["_lk_said"] = said
            self.log.warning(said)

    def _held_level(self) -> str:
        return self.state.diagnostics.level if self.state.diagnostics is not None else "unknown"

    def _status(self, publish: set[str], *, error: BaseException | None, level: str) -> dict[str, Any]:
        """The State Machine box's shell: give the machine its context, keep its state in `state.sm_state`, and
        return the machine ports to publish ({port: value}): each of `lifecycle`, `mode`, `activity` only when it
        changed, or when a get_status asked for it (PEP 0010)."""
        driver_status, raised = self._call("status", self.read_status, refusal=False)
        # WHY "active", not self.lifecycle: a step only runs while active (like_keras A88), and a component stepped by
        # hand (update(), no deployment) still reads "unconfigured" there
        return self._advance(self._machine_inputs(error=error is not None, diagnostics_level=level,
                                                  driver_status=None if raised is not None else driver_status,
                                                  lifecycle="active"), publish=publish)

    def _machine_inputs(self, **part: Any) -> dict[str, Any]:
        from robot_components.status import part_inputs

        return {**part_inputs(control_enabled=self.state.control_enabled, **part), **self.machine_inputs()}

    def _advance(self, inputs: dict[str, Any], *, publish: set[str]) -> dict[str, Any]:
        """One machine step from `state.sm_state`; the machine ports whose value changed (or were asked for)."""
        # WHY imported here (like_keras A75): the status machine needs python-statemachine, and importing this package
        # must not (the hardware tree, robot_components.hardware, is used where it is not installed)
        from robot_components.status import machine, step

        state = self.state
        state.sm_state, state.status = step(machine(self.machine), state.sm_state or state.status, inputs)
        if state.activity == Activity.RUNNING and state.status != Mode.OPERATIONAL:  # WHY: left operational mid-task
            self.set_activity(Activity.FAILED, state.activity_code, f"interrupted: {state.status}.{state.sm_state}")
        lifecycle, mode = str(inputs.get("lifecycle", "active")), state.status or "initialization"
        activity = json.dumps([state.activity, state.activity_code, state.activity_message,
                               sorted(state.activity_values.items())])
        outs: dict[str, Any] = {}
        if lifecycle != state.sent_lifecycle or "lifecycle" in publish:
            state.sent_lifecycle = outs["lifecycle"] = lifecycle
        if mode != state.sent_mode or "mode" in publish:
            state.sent_mode = outs["mode"] = mode
        if activity != state.sent_activity or "activity" in publish:
            state.sent_activity = activity
            outs["activity"] = self._activity_status()
        return outs

    @property
    def status(self) -> Any:
        """Where the component is now, all three levels in one value: a robot_msgs `ComponentStatus` (lifecycle /
        mode.leaf / activity + its detail). Held, never published: each level goes out on its own port when it changes
        (PEP 0010), and this is what they add up to (Zach, 2026-12-12: "internally we can hold a component status which
        is just like a type that kinda hodls the current value for each of thoose things")."""
        from robot_msgs.std import ComponentStatus, Header

        state = self.state
        mode = state.status or "initialization"
        return ComponentStatus(header=Header(stamp=self.dx_clock(), meta=state.activity_values),
                               path=self.diagnostic_path(), lifecycle=state.sent_lifecycle or "unconfigured",
                               mode=mode, leaf=state.sm_state if state.sm_state not in ("", mode) else "",
                               activity=state.activity, code=state.activity_code, message=state.activity_message)

    def _activity_status(self) -> Any:
        from robot_msgs.std import ActivityStatus, Header

        state = self.state
        return ActivityStatus(header=Header(stamp=self.dx_clock(), meta=state.activity_values),
                              path=self.diagnostic_path(), activity=state.activity, code=state.activity_code,
                              message=state.activity_message)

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


def _activity_code(name: str) -> str:
    """A utility's name as an activity code: lowercase snake_case ("Rezero" -> "rezero", "set-zero" -> "set_zero")."""
    import re

    code = re.sub(r"[^a-z0-9_.]+", "_", re.sub(r"(?<=[a-z0-9])(?=[A-Z])", "_", str(name)).lower()).strip("_.")
    return code if code and code[0].isalpha() else f"utility_{code}".strip("_")


def _fields(config: Any) -> list[tuple[str, Any]]:
    """(name, value) of a config dataclass's fields in declaration order (the request order), its header left out."""
    if config is None or not dataclasses.is_dataclass(config):
        return []
    return [(f.name, getattr(config, f.name)) for f in dataclasses.fields(config) if f.name != "header"]


def _declared_tiers(config: Any) -> dict[str, str] | None:
    """The tiers a config declares itself (header.meta["apply"], JSON {field: tier}), or None."""
    text = (getattr(getattr(config, "header", None), "meta", None) or {}).get("apply")
    if not text:
        return None
    try:
        declared = json.loads(text)
    except ValueError:
        return None
    if not isinstance(declared, dict):
        return None
    return {str(name): str(tier) for name, tier in declared.items() if tier in TIERS}


def _same(a: Any, b: Any) -> bool:
    """A value already in effect: equal, numbers to 1e-9 relative (a read back through a unit conversion), bools exact."""
    if isinstance(a, bool) or isinstance(b, bool):
        return a is b
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        return abs(float(a) - float(b)) <= 1e-9 * max(1.0, abs(float(a)), abs(float(b)))
    try:
        return bool(a == b)
    except (TypeError, ValueError):
        return False


def _message_like(message: Any, values: dict[str, Any], meta: dict[str, str]) -> Any:
    """A message of `message`'s type with only `values` set (the rest left at their defaults, None = leave as is) and
    the vendor meta passed through; None when the type cannot be built that way."""
    kwargs = dict(values)
    header = getattr(message, "header", None)
    if header is not None and hasattr(header, "meta"):
        kwargs["header"] = dataclasses.replace(header, meta=meta)
    try:
        return type(message)(**kwargs)
    except (TypeError, ValueError):
        return None


__all__ = ["ACTUATOR_INPUTS", "CONTROL_META", "GETS", "OUTCOMES", "TIERS", "SEVERITY", "STANDARD_INPUTS", "STANDARD_OUTPUTS", "Finding", "RobotComponent",
           "log_message", "runtime_condition"]
