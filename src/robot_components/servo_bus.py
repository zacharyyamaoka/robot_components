"""`ServoBusComponent`: ONE component per CAN adapter, every servo on it an addressed channel, any `ServoBusDriver` inside.

    from robot_components import ServoBusComponent
    from driver_moteus.bus_part import MoteusBusPart

    arm_bus = ServoBusComponent(driver=MoteusBusPart("arm_bus", {"j1": 11, "j2": 12}, transport=adapter))
    out = arm_bus.update(set_state=ServoCommand(name=("j1", "j2"), position=np.array([0.1, 0.2])))
    out.current_state            # one ServoState: every joint, one stamp
    out.j1__current_state        # a projection: j1's own ServoState, the same stamp
    out.j1__diagnostics          # j1's own DiagnosticRecord (path "arm_bus/j1"); RobotDx draws arm_bus/j1 as a child

Zach, 2026-12-12: "we basically never communciate directly to each servo." "the simplest would be for us to just know
ahead of time which servos are on what bus. that is important hardware information." "you send it to each servo and
then it combines in the backend (feels messy)" "You have a bus. you can always send a message toa single servo on the
bus by address by id basically.." "the happy path is basically like control of all of the servos as well." "we want
out software architecture to reflect the hardware ... have them all communicate with the BusComponent." "we want each
servo to also have its own like diaginstics state and everything." "In reality there is just the 1 component. Ok so
yes in actualy code there should only every be the 1 component. then I guess its just a visualization thing that
different renders can do if they want to show the children essentially. just like robotdx does."

So (design: bam_roadmap reports/architecture-prior-art-m1-2026-12-12.html, "Round 2 -> Bus ownership (gap 2)", P1):

- **One component, its class generated from the channel list** (`servo_bus_class`, as `hardware.part_class` generates a
  part's class from its contract): like_keras ports are class attributes, so the per-servo projections exist on the
  class, one pair per channel. `ServoBusComponent(driver=bus)` builds the class of `bus.channels` for you.
- **The happy path is joint-named**: `set_state` takes one multi-joint ServoCommand (any subset of the channels);
  `current_state` is one ServoState for every channel with ONE stamp (one exchange, one sample).
- **Per-servo projections**, the names the owner deployment already exposes (driver_moteus_owner PORTS):
  `<joint>__current_state` (that joint's slice, the bus's stamp; not sent while the board is not heard) and
  `<joint>__diagnostics` (that joint's own ServoDiagnostics over its own dx_state, path `<bus>/<joint>`). The bus's
  own `diagnostics` is the worst of them (the joint named in its message).
- **One forward = one exchange**: `driver.command(set_state)` latches, `driver.exchange()` sends every board's frame in
  one bounded exchange and decodes every reply. A board that does not answer costs only itself: its channel reads
  `NotHeard` at error after `Config.not_heard_after` exchanges in a row without its reply.
- **A88**: `configure` (unconfigured -> inactive) checks the driver against the protocol and its channels against this
  class's, so a bus wired to the wrong hardware never activates; `activate` repeats the check for an eager `update()`.
"""

from __future__ import annotations

import dataclasses
import keyword
from typing import Any

from like_keras.component import In, Out, path

from robot_components import diagnostics as dx
from robot_components.diagnostics import ServoDiagnostics
from robot_components.driver_protocols import ServoBusDriver, missing_calls
from robot_components.part import PartComponent
from robot_components.reporting import SEVERITY

STATE_COLUMNS = ("position", "velocity", "effort", "temperature", "voltage", "fault")


class ServoBusComponent(PartComponent):
    """Every servo on one adapter on ports, any ServoBusDriver inside (module docstring). Build it with
    `ServoBusComponent(driver=bus)`; its class is `servo_bus_class(bus.channels)`."""

    protocol = ServoBusDriver
    channels: tuple[str, ...] = ()  # the joint names this class has projections for (servo_bus_class sets it)

    @dataclasses.dataclass(frozen=True)
    class Config(PartComponent.Config):
        """Each channel's diagnostics spec (one ServoDiagnostics, judged per channel) and when a silent board is
        NotHeard."""

        dx: ServoDiagnostics = ServoDiagnostics()
        # WHY 10 exchanges (0.1 s at the owner's 100 Hz): one lost reply is a blip the next exchange repairs
        # (RealMoteusServoPart's "skipped to the next cycle"); ten in a row is a board that is gone, well inside the
        # boards' 0.25 s watchdog
        not_heard_after: int = 10

    @dataclasses.dataclass
    class State(PartComponent.State):
        channel_dx: dict = dataclasses.field(default_factory=dict)  # joint -> its dx_state (robot_diagnostics)
        unheard: dict = dataclasses.field(default_factory=dict)  # joint -> exchanges in a row without its reply
        channel_diagnostics: dict = dataclasses.field(default_factory=dict)  # joint -> its last DiagnosticRecord

    set_state = In("control/ServoCommand", optional=True)
    set_config = In("control/ServoConfig", optional=True, fresh=True)
    current_state = Out("control/ServoState")
    current_config = Out("control/ServoConfig")

    machine = "servo.scxml"  # the part rows + a latched board fault -> maintenance.faulted

    def __new__(cls, driver: Any = None, config: Any = None, **params: Any) -> ServoBusComponent:
        # WHY here: the projections are class-level ports, so the class depends on the driver's channels; the caller
        # writes ServoBusComponent(driver=bus) and never names the generated class
        if cls is ServoBusComponent and driver is not None:
            cls = servo_bus_class(tuple(getattr(driver, "channels", ()) or ()))
        return super().__new__(cls)

    # ------------------------------------------------------------------------------------------ lifecycle (A88)

    def configure(self) -> None:
        """unconfigured -> inactive: the driver answers ServoBusDriver and drives exactly this class's channels."""
        self._check_driver()

    def activate(self) -> None:
        self._check_driver()
        super().activate()
        self.__dict__["_channel_records"] = None

    def _check_driver(self) -> None:
        driver, name = self.__dict__.get("driver"), type(self).__name__
        if driver is None:
            raise RuntimeError(f"{path(self)} has no driver: build it with ServoBusComponent(driver=...)")
        missing = missing_calls(driver, self.protocol)
        if missing:
            raise TypeError(f"{name}(driver={type(driver).__name__}): the driver lacks {list(missing)} of "
                            f"{self.protocol.__name__} (robot_components.driver_protocols)")
        if tuple(driver.channels) != self.channels:
            raise ValueError(f"{name} has projections for {list(self.channels)}, but its driver drives "
                             f"{list(driver.channels)}: build it with ServoBusComponent(driver=...)")

    # ------------------------------------------------------------------------------------------ the step

    def machine_inputs(self) -> dict[str, Any]:
        """`fault_code`: the largest board fault code among the channels heard (0 = none)."""
        fault = getattr(self.state.reading, "fault", None)
        codes = [int(code) for code in (fault if fault is not None else ()) if code == code]  # NaN-safe
        return {"fault_code": max((code for code in codes if code > 0), default=0)}

    def step(self, inputs: dict[str, Any], publish: set[str], *,
             changed: bool) -> tuple[dict[str, Any], Any, BaseException | None]:
        command = inputs.get("set_state")
        if command is not None:
            if self.state.control_enabled:
                self._call("set_state", self.driver.command, command)  # latched: the exchange carries it
            else:
                self._refuse("set_state")  # WHY: disabled never commands the driver; the refusal says why
        # WHY one call: every board's frame goes out in ONE bounded exchange (the bus's whole point)
        reading, read_error = self._call("exchange", self.driver.exchange, None, refusal=False)
        self.state.reading = reading
        values: dict[str, Any] = {"current_state": reading}
        if reading is not None:
            self.state.current_state = reading
        not_heard = set(filter(None, reading.header.meta.get("not_heard", "").split(","))) if reading is not None \
            else set(self.channels)
        now, spec = self.dx_clock(), self.dx_spec()
        for index, joint in enumerate(self.channels):
            projection = None if joint in not_heard else _channel(reading, index, joint)
            missed = self.state.unheard.get(joint, 0)
            self.state.unheard[joint] = 0 if projection is not None else missed + 1
            if (self.state.unheard[joint] == self.config.not_heard_after
                    or (projection is not None and missed >= self.config.not_heard_after)):
                # WHY now, not at the next ~1 Hz evaluation: a board falling off the bus (or coming back) is news the
                # moment it happens, as a status change is (RobotComponent re-evaluates on a new status too)
                publish.add("diagnostics")
            # WHY every exchange, a missed one too (None): the channel's heartbeat ages on its own dx_state, so one
            # silent board is diagnosed from its own channel and charges no other
            self.state.channel_dx[joint] = dx.observe(spec, self.state.channel_dx.get(joint) or dx.initial_state(spec),
                                                      projection, now)
            values[f"{joint}__current_state"] = projection
        return values, None, read_error

    def diagnose_now(self, now: float) -> Any:
        """Each channel's own record (published on its `<joint>__diagnostics` this step), and the bus's: the worst."""
        from robot_msgs.std import DiagnosticRecord, Header

        spec, period, uptime = self.dx_spec(), self._expected_period(), self._uptime()
        records: dict[str, Any] = {}
        for joint in self.channels:
            record = dx.diagnose(spec, self.state.channel_dx.get(joint) or dx.initial_state(spec), now,
                                 path=f"{self.diagnostic_path()}/{joint}", expected_period_s=period,
                                 uptime_s=uptime)[0]
            missed = self.state.unheard.get(joint, 0)
            if missed >= self.config.not_heard_after:
                address = self.driver.channels.get(joint)
                record = dataclasses.replace(record, level="error", code="NotHeard",
                                             message=f"{joint} (address {address}) has not answered in {missed} "
                                                     "exchanges in a row")
            records[joint] = record
        self.__dict__["_channel_records"] = records
        worst = max(records.items(), key=lambda item: SEVERITY.get(item[1].level, 1), default=None)
        if worst is None or worst[1].level == "ok":
            return DiagnosticRecord(header=Header(stamp=now), path=self.diagnostic_path(), level="ok",
                                    message=f"{len(records)} channels ok", mode="offline", expected_period_s=period,
                                    uptime_s=uptime)
        joint, record = worst
        return DiagnosticRecord(header=Header(stamp=now), path=self.diagnostic_path(), level=record.level,
                                code=record.code, message=f"{joint}: {record.message}", mode="offline",
                                expected_period_s=period, uptime_s=uptime)

    def forward(self, **inputs: Any) -> tuple[Any, ...]:
        self.__dict__["_channel_records"] = None
        outputs = list(super().forward(**inputs))
        records = self.__dict__.get("_channel_records")
        if records:
            outs, mode = type(self)._lk_outs, self.state.status or "offline"
            for joint, record in records.items():
                record = dataclasses.replace(record, mode=mode)
                self.state.channel_diagnostics[joint] = record
                outputs[outs.index(f"{joint}__diagnostics")] = record
        return tuple(outputs)


def _channel(reading: Any, index: int, joint: str) -> Any:
    """Channel `index` of the bus's ServoState as that joint's own ServoState: the same stamp and seq."""
    from robot_msgs.control import ServoState
    from robot_msgs.std import Header

    columns = {name: [float(getattr(reading, name)[index])] for name in STATE_COLUMNS
               if getattr(reading, name) is not None}
    meta = {key: value for key, value in reading.header.meta.items() if key == f"limit.{joint}"}
    return ServoState(name=(joint,), seq=reading.seq,
                      header=Header(stamp=reading.header.stamp, frame_id=joint, meta=meta), **columns)


_CLASSES: dict[tuple[str, ...], type] = {}


def servo_bus_class(channels: tuple[str, ...]) -> type[ServoBusComponent]:
    """The ServoBusComponent class with a `<joint>__current_state` / `<joint>__diagnostics` pair per channel, made once
    per channel list and registered in this module, so `module:qualname` names it (a deployment sheet's impl)."""
    channels = tuple(str(joint) for joint in channels)
    if not channels:
        raise ValueError("a servo bus needs at least one channel (joint name -> address)")
    bad = [joint for joint in channels if not joint.isidentifier() or keyword.iskeyword(joint) or "__" in joint]
    if bad or len(set(channels)) != len(channels):
        raise ValueError(f"channel names become port names: {bad or channels} must be distinct identifiers without "
                         "'__'")
    cls = _CLASSES.get(channels)
    if cls is None:
        ports: dict[str, Any] = {"channels": channels}
        for joint in channels:
            ports[f"{joint}__current_state"] = Out("control/ServoState")
            ports[f"{joint}__diagnostics"] = Out("std/DiagnosticRecord", monitor=True)
        name = "ServoBusComponent_" + "_".join(channels)
        cls = type(name, (ServoBusComponent,), ports)
        cls.__module__, cls.__qualname__ = __name__, name
        globals()[name] = cls
        _CLASSES[channels] = cls
    return cls


__all__ = ["ServoBusComponent", "servo_bus_class"]
