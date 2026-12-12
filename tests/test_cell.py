"""The inside of the cell: Zach's Sep 4 component drawing ("Comopnent is the cell of the system", vault
`Sources/Images/Pasted image 20260904171532.png`), the three boxes this package builds inside RobotComponent:

- **State Machine -> status**: a pure `transition(...)` over robot_msgs std.MODES, fed by the core's error, the
  diagnostics and `control`;
- **(Bool) control**: an enable input; disabled, the component never commands its driver but still reads and diagnoses;
- **diagnostics() -> dx**: per-type specs that are plain frozen data (robot_diagnostics' tasks + thresholds), `observe`
  on every read into the component's `dx_state`, `diagnose` on a slow cadence (~1 Hz).

Zach, Daily Note 2026-12-10: "I guess you can almost have like standard CameraDigaoinstics though etc so then all each
thing needs to do is kinda define the variables for the diagnistics. and then if you want to extend it you can always do
that"; "the standard way I would say is in a component callback on like 1 hz or something you almost trigger it to
like compute".
"""

from __future__ import annotations

import dataclasses
import itertools
import json
import re
import types
import uuid

import like_keras as lk
import numpy as np
import pytest
from robot_msgs.control import ServoCommand, ServoConfig, ServoState
from robot_msgs.interaction import CommandRequest
from robot_msgs.sensor import Image, RgbdFrame
from robot_msgs.std import Activity, DiagnosticRecord, Header, Mode
from robot_msgs.std.diagnostic_record import LEVELS, MODES

import robot_components as pt
from robot_components.diagnostics import diagnose, dx_due, initial_state, observe
from robot_diagnostics import Limits
from robot_diagnostics.live import BoxChart
from robot_components.status import transition


def unique(prefix: str) -> str:
    return f"{prefix}_{uuid.uuid4().hex[:8]}"


def request(verb: str, *, dry_run: bool = False) -> CommandRequest:
    return CommandRequest(header=Header(stamp=0.0), request_id="r1", source="test", text=verb, verb=verb,
                          args=(1.0,) if dry_run else ())


class RecordingServo:
    """A ServoDriver that records every call that commands it (command, configure, run) and reads what the test sets."""

    def __init__(self, name: str = "j1"):
        self.name, self.stamp = name, 0.0
        self.commands, self.configured, self.ran = [], [], []
        self.next = dict(position=0.0, velocity=0.0, effort=0.0, temperature=30.0, fault=0)
        self.mode, self.read_error = "operational", None
        self._settings = ServoConfig(max_effort=2.0, max_velocity=3.0, watchdog_timeout=0.1)

    def read(self):
        if self.read_error is not None:
            raise self.read_error
        self.stamp += 0.01
        values = self.next
        return ServoState(name=(self.name,), position=np.array([values["position"]]),
                          velocity=np.array([values["velocity"]]), effort=np.array([values["effort"]]),
                          temperature=np.array([values["temperature"]]), fault=np.array([values["fault"]]),
                          header=Header(stamp=self.stamp))

    def command(self, command):
        self.commands.append(command)

    def status(self):
        if isinstance(self.mode, Exception):
            raise self.mode
        return self.mode

    def utilities(self):
        return ()

    def run(self, name, *, dry_run=False):
        self.ran.append(name)
        raise KeyError(f"{name!r} is not a utility of {self.name!r}")

    def settings(self):
        return self._settings

    def configure(self, changes):
        self.configured.append(changes)
        self._settings = dataclasses.replace(self._settings, max_effort=changes.max_effort)
        return self._settings


def hold(name: str = "j1") -> ServoCommand:
    return ServoCommand(name=(name,), position=np.zeros(1))


# ------------------------------------------------------------------------------------- the state machine (pure)

OK = dict(error=False, diagnostics_level="ok", control_enabled=True, driver_status="operational")

TABLE = [
    # (previous, the inputs that differ from a clean step, expected status, why)
    ("operational", {"driver_status": None}, "offline", "status() raised: the part cannot say it is ready"),
    ("operational", {"driver_status": "flying"}, "offline", "a status outside std.MODES is never published"),
    ("operational", {"driver_status": "offline"}, "offline", "the driver says offline"),
    ("operational", {"driver_status": "software_update", "error": True}, "software_update",
     "the driver owns its own lifecycle phases, reads may fail while it flashes"),
    ("operational", {"driver_status": "initialization", "control_enabled": False}, "initialization",
     "the driver is booting; control cannot make it ready"),
    ("operational", {"error": True}, "offline", "the core raised: no output this step"),
    ("operational", {"error": True, "control_enabled": False}, "offline", "unreachable outranks disabled"),
    ("offline", {}, "initialization", "back from offline: one clean step in initialization first"),
    ("offline", {"control_enabled": False}, "initialization", "back from offline, even when disabled"),
    ("operational", {"control_enabled": False}, "maintenance", "disabled on purpose: out of service, not broken"),
    ("operational", {"driver_status": "maintenance"}, "maintenance", "the driver is in maintenance (calibrating)"),
    ("", {"diagnostics_level": "unknown"}, "initialization", "nothing evaluated yet: never operational"),
    ("", {}, "operational", "the first clean step with diagnostics"),
    ("initialization", {}, "operational", "a clean step after initialization"),
    ("maintenance", {}, "operational", "re-enabled"),
    ("operational", {"diagnostics_level": "warn"}, "operational", "severity is not readiness"),
    ("operational", {"diagnostics_level": "error"}, "operational", "severity is not readiness"),
]


@pytest.mark.parametrize("previous, changes, expected, why", TABLE, ids=[row[3] for row in TABLE])
def test_the_status_table(previous, changes, expected, why):
    assert transition(previous, **{**OK, **changes}) == expected, why


def test_every_input_combination_gives_a_robot_msgs_mode():
    """Exhaustive: whatever comes in, the status is one of std.MODES (a DiagnosticRecord refuses anything else)."""
    for previous, error, level, enabled, driver in itertools.product(
            ("", *MODES), (False, True), LEVELS, (False, True), (None, "bogus", *MODES)):
        status = transition(previous, error=error, diagnostics_level=level, control_enabled=enabled,
                            driver_status=driver)
        assert status in MODES, (previous, error, level, enabled, driver, status)


def test_the_component_status_comes_from_the_state_machine():
    driver = RecordingServo()
    servo = pt.ServoComponent(driver=driver)
    assert servo.update().mode == "operational"
    assert servo.update().mode is None, "published on change only"
    driver.read_error = OSError("bus gone")
    out = servo.update()
    assert out.mode == "offline" and out.diagnostics.code == "ReadFailed" and out.diagnostics.mode == "offline"
    driver.read_error = None
    assert servo.update().mode == "initialization"
    assert servo.update().mode == "operational"
    driver.mode = RuntimeError("no answer")
    assert servo.update().mode == "offline", "a status() that raises is still offline"
    driver.mode = "maintenance"
    assert servo.update().mode == "initialization" and servo.update().mode == "maintenance"


# ------------------------------------------------------------------------------------- the control input


def test_control_is_a_standard_bool_input_that_defaults_to_enabled():
    assert pt.STANDARD_INPUTS == ("set_config", "request", "control")
    assert pt.RobotComponent._lk_ports["control"].type is bool
    driver = RecordingServo()
    servo = pt.ServoComponent(driver=driver)
    servo.update(set_state=hold())
    assert len(driver.commands) == 1 and servo.state.control_enabled, "existing wiring (no control) still commands"


def test_disabled_the_component_never_commands_its_driver_but_still_reads_and_diagnoses():
    driver = RecordingServo()
    servo = pt.ServoComponent(driver=driver)
    out = servo.update(control=False, set_state=hold(), set_config=ServoConfig(max_effort=1.0))
    assert driver.commands == [] and driver.configured == []
    assert "control is disabled" in servo.state.refusal
    assert isinstance(out.current_state, ServoState), "reads still run"
    assert isinstance(out.diagnostics, DiagnosticRecord) and out.diagnostics.level == "ok", "diagnostics still run"
    assert out.mode == "maintenance" and out.diagnostics.mode == "maintenance"
    assert out.current_config.max_effort == 2.0, "a refused set_config publishes what reads back"
    refused = servo.update(request=request("identify"))
    assert refused.response.status == "refused" and "control is disabled" in refused.response.text
    assert driver.ran == [], "no utility runs, dry run or not"
    assert servo.update(request=request("identify", dry_run=True)).response.status == "refused"
    asked = servo.update(request=request("get_config"))
    assert asked.response.status == "done" and asked.current_config is not None, "gets are reads: still answered"


def test_control_holds_until_it_changes():
    driver = RecordingServo()
    servo = pt.ServoComponent(driver=driver)
    servo.update(control=False)
    servo.update(set_state=hold())
    assert driver.commands == [], "disabled holds across steps where control did not arrive"
    out = servo.update(control=True, set_state=hold())
    assert len(driver.commands) == 1 and out.mode == "operational"


# ------------------------------------------------------------------------------------- diagnostics as data
# WHY these rows changed (2026-12-10, the swap onto robot_diagnostics 0.2.0): the specs are robot_diagnostics' own
# (robot_components.diagnostics re-exports them). Its thresholds and codes replace the placeholder's: board temperature
# warns over 60 Cel and errors over 70 Cel (was a warn over 80 Cel), every condition is judged over a 10 s window of the
# caller's clock, and codes are `<Task>.<Finding>` (Temperature.MaxAboveErrorLimit, was OverTemperature).


@pytest.mark.parametrize("spec_type", [pt.ServoDiagnostics, pt.CameraDiagnostics, pt.RgbdCameraDiagnostics])
def test_each_spec_is_plain_frozen_data(spec_type):
    spec = spec_type()
    assert dataclasses.is_dataclass(spec) and isinstance(spec, pt.Diagnostics)
    with pytest.raises(dataclasses.FrozenInstanceError):
        spec.member = 9
    tasks = dict(spec.tasks())
    assert tasks and all(dataclasses.is_dataclass(task) for task in tasks.values())
    for field in dataclasses.fields(spec):  # data only: frozen task dataclasses and plain settings
        assert not callable(getattr(spec, field.name)), field.name


SETTINGS = ServoConfig(max_effort=2.0, max_velocity=3.0)


def servo_reading(stamp: float = 1.0, **values) -> ServoState:
    return ServoState(name=("j1",), position=np.zeros(1), velocity=np.array([values.get("velocity", 0.0)]),
                      effort=np.array([values.get("effort", 0.0)]),
                      temperature=np.array([values.get("temperature", 30.0)]),
                      fault=np.array([values.get("fault", 0)]), header=Header(stamp=stamp))


def rollup_after(spec, readings, *, start: float = 100.0, period: float = 0.02) -> DiagnosticRecord:
    """observe each reading at `start + i * period` on the caller's clock, then diagnose: the rollup record."""
    dx_state = initial_state(spec)
    now = start
    for i, reading in enumerate(readings):
        now = start + i * period
        dx_state = observe(spec, dx_state, reading, now)
    return diagnose(spec, dx_state, now, path="j1")[0]


def servo_readings(values: dict) -> list:
    if values.get("none"):
        return [None]
    if values.get("frozen"):  # the driver hands back the same sample: its stamp stops moving
        return [servo_reading(1.0, **values) for _ in range(5)]
    return [servo_reading(1.0, **values)]


@pytest.mark.parametrize("values, level, code", [
    ({}, "ok", ""),
    ({"none": True}, "warn", "Heartbeat.NoReading"),
    ({"fault": 33}, "error", "ServoFault.33"),
    ({"temperature": 95.0}, "error", "Temperature.MaxAboveErrorLimit"),
    ({"temperature": 65.0}, "warn", "Temperature.MaxAboveWarnLimit"),
    ({"frozen": True}, "warn", "Stamp.AboveWarnLimit"),
    ({"effort": -1.99}, "warn", "Saturation.AboveWarnLimit"),
    ({"velocity": 4.0}, "warn", "Overspeed.AboveWarnLimit"),
    ({"fault": 7, "temperature": 95.0}, "error", "Temperature.MaxAboveErrorLimit"),
])
def test_diagnose_is_a_pure_function_of_the_spec_and_the_dx_state(values, level, code):
    record = rollup_after(pt.ServoDiagnostics().with_settings(SETTINGS), servo_readings(values))
    assert (record.level, record.code) == (level, code), record.message


def test_observe_never_changes_the_dx_state_it_is_given_and_the_state_is_plain_json():
    spec = pt.ServoDiagnostics()
    before = observe(spec, initial_state(spec), servo_reading(1.0), 100.0)
    frozen = json.dumps(before, sort_keys=True)
    observe(spec, before, servo_reading(1.02, temperature=95.0), 100.02)
    assert json.dumps(before, sort_keys=True) == frozen
    assert json.loads(frozen) == before, "dx_state round-trips through JSON (it lives in the component's State)"


def test_angular_values_are_shown_in_degrees():
    spec = pt.ServoDiagnostics().with_settings(SETTINGS)
    dx_state = initial_state(spec)
    dx_state = observe(spec, dx_state, servo_reading(1.0, velocity=4.0), 100.0)
    records = {record.path: record for record in diagnose(spec, dx_state, 100.0, path="j1")}
    message = records["j1.overspeed"].message
    assert not re.search(r"\brad", message) and "deg/s" in message, message
    assert "189" in message, message  # the cap: 1.1 x 3 rad/s = 3.3 rad/s = 189.1 deg/s


def test_camera_specs():
    def image(data, stamp):
        return Image(data=data, encoding="rgb8", header=Header(stamp=stamp))

    def frames(make, n=1):
        return [make(1.0 + i / 30.0) for i in range(n)]

    card = np.arange(48, dtype=np.uint8).reshape(4, 4, 3)
    blank = np.zeros((4, 4, 3), dtype=np.uint8)
    holey = Image(data=np.array([[0.0, 0.0], [0.0, 0.5]], dtype=np.float32), encoding="32FC1", header=Header(stamp=1.0))
    full = Image(data=np.full((2, 2), 0.5, dtype=np.float32), encoding="32FC1", header=Header(stamp=1.0))

    def rgbd(depth):
        return lambda stamp: RgbdFrame(color=image(card, stamp), depth=depth, header=Header(stamp=stamp))

    camera, rgbd_spec = pt.CameraDiagnostics(), pt.RgbdCameraDiagnostics()
    assert rollup_after(camera, frames(lambda t: image(card, t)), period=1 / 30).level == "ok"
    assert rollup_after(camera, frames(lambda t: image(blank, t)), period=1 / 30).code == "Blank.AboveWarnLimit"
    assert rollup_after(camera, [None]).code == "Heartbeat.NoReading"
    assert rollup_after(rgbd_spec, frames(rgbd(full)), period=1 / 30).level == "ok"
    assert rollup_after(rgbd_spec, frames(rgbd(holey)), period=1 / 30).code == "DepthValid.MeanBelowWarnLimit"
    lenient = dataclasses.replace(rgbd_spec, depth_valid=dataclasses.replace(rgbd_spec.depth_valid,
                                                                             mean=Limits(warn_low=20.0)))
    assert rollup_after(lenient, frames(rgbd(holey)), period=1 / 30).level == "ok"


@dataclasses.dataclass(frozen=True)
class ColdRoomServoDiagnostics(pt.ServoDiagnostics):
    """A part extends its type's spec: one more task, the rest inherited."""

    cold: BoxChart | None = BoxChart(source="temperature", unit="Cel", headline="min", min=Limits(warn_low=5.0),
                                     limits_from="his", title="cold board")


def test_a_part_extends_its_types_spec():
    assert rollup_after(ColdRoomServoDiagnostics(), servo_readings({"temperature": 2.0})).code == "Cold.MinBelowWarnLimit"
    assert rollup_after(ColdRoomServoDiagnostics(),
                        servo_readings({"temperature": 95.0})).code == "Temperature.MaxAboveErrorLimit"
    driver = RecordingServo()
    driver.next["temperature"] = 2.0
    servo = pt.ServoComponent(driver=driver, dx=ColdRoomServoDiagnostics())
    assert servo.update().diagnostics.code == "Cold.MinBelowWarnLimit"
    spec = pt.ServoDiagnostics()
    replaced = dataclasses.replace(spec, temperature=dataclasses.replace(spec.temperature, max=Limits.at_most(25.0)))
    assert rollup_after(replaced, servo_readings({})).code == "Temperature.MaxAboveErrorLimit", \
        "dataclasses.replace tunes a threshold"


def test_a_task_with_an_impossible_window_is_refused_when_built():
    with pytest.raises(ValueError, match="window_s"):
        BoxChart(source="temperature", window_s=0.0)


def test_the_component_carries_its_spec_in_config():
    spec = pt.ServoDiagnostics()
    hot = dataclasses.replace(spec, temperature=dataclasses.replace(spec.temperature, max=Limits.at_most(50.0)))
    servo = pt.ServoComponent(driver=RecordingServo(), dx=hot)
    assert servo.config.dx.temperature.max == Limits.at_most(50.0)
    servo.driver.next["temperature"] = 60.0
    assert servo.update().diagnostics.code == "Temperature.MaxAboveErrorLimit"
    assert isinstance(pt.RgbdCameraComponent.Config().dx, pt.RgbdCameraDiagnostics)
    assert type(pt.CameraComponent.Config().dx) is pt.CameraDiagnostics


class ClockedServo(pt.ServoComponent):
    """A ServoComponent whose diagnostics clock the test holds (eager update() has none; the component uses wall time)."""

    def dx_clock(self) -> float:
        return self.__dict__["clock"]


def test_the_component_keeps_dx_state_in_its_state_and_observes_every_read():
    driver = RecordingServo()
    servo = ClockedServo(driver=driver)
    servo.__dict__["clock"] = 100.0
    for step in range(5):
        servo.__dict__["clock"] = 100.0 + 0.02 * step
        servo.update()
    assert servo.state.dx_state["readings"] == 5 and servo.state.dx_state["t"] == pytest.approx(100.08)
    assert json.loads(json.dumps(servo.state.dx_state)) == servo.state.dx_state


def test_conditions_are_judged_over_a_10_s_window():
    """A hot board that cooled stays an error until the reading leaves the window (10 s), then the part reads ok."""
    driver = RecordingServo()
    servo = ClockedServo(driver=driver)
    servo.__dict__["clock"] = 100.0
    driver.next["temperature"] = 95.0
    servo.update()
    driver.next["temperature"] = 30.0
    for clock, level in [(100.02, "error"), (102.0, "error"), (109.0, "error"), (111.0, "ok"), (111.02, "ok")]:
        servo.__dict__["clock"] = clock
        record = servo.update().diagnostics
        assert record.level == level, (clock, record.code, record.message)
    assert record.code == ""


# ------------------------------------------------------------------------------------- the slow cadence


@pytest.mark.parametrize("now, last, period, due", [
    (100.0, None, 1.0, True),  # never evaluated
    (0.0, 0.0, 1.0, True),  # eager update(): no clock, every update is one deliberate step
    (100.5, 100.0, 1.0, False),
    (101.0, 100.0, 1.0, True),
    (100.01, 100.0, 0.0, True),  # a period of 0: every step
])
def test_dx_due(now, last, period, due):
    assert dx_due(now, last, period) is due


def run_servo(hz: float, seconds: float, **params) -> tuple[int, int]:
    """Runs a servo in a deployment; returns (states seen, diagnostics records seen)."""

    class Watch(lk.Component):
        servo_state = lk.In(ServoState, optional=True, fresh=True)  # fresh: counted the step it arrives, once
        servo_dx = lk.In(DiagnosticRecord, optional=True, fresh=True)

        def activate(self):
            self.states, self.records = 0, 0

        def forward(self, servo_state, servo_dx):
            self.states += servo_state is not None
            self.records += servo_dx is not None

    with lk.System(unique("cell")) as cell:
        servo, watch = pt.ServoComponent(driver=RecordingServo(), **params), Watch()
        servo_out = servo()
        watch(servo_state=servo_out.current_state, servo_dx=servo_out.diagnostics)
    deployment = lk.Deployment(cell)
    deployment.place(cell.servo, hz=hz)
    deployment.place(cell.watch, hz=hz)
    deployment.start(until=seconds)
    deployment.stop()
    return watch.states, watch.records


def test_diagnostics_publish_at_about_1_hz_while_state_publishes_every_step():
    states, records = run_servo(50, 2.5)
    assert states >= 50, states
    assert 2 <= records <= 4, f"{records} diagnostics records in 2.5 s at the default 1 Hz"


def test_the_diagnostics_period_is_configurable():
    _, records = run_servo(50, 2.5, dx_period_s=0.1)
    assert records >= 15, records


def test_the_servo_keeps_its_machine_state_and_publishes_status_only_when_the_box_changes():
    """Zach, 2026-12-11: the component holds "SM state" and gives the machine context; status goes out lazily."""
    driver = RecordingServo()
    servo = pt.ServoComponent(driver=driver)
    first = servo.update()
    assert (servo.state.sm_state, first.mode) == ("ready", "operational")
    assert servo.update().mode is None, "same box: nothing published"
    driver.next["fault"] = 33
    out = servo.update()
    assert (servo.state.sm_state, out.mode) == ("faulted", "maintenance"), "a latched board fault: not ready"
    assert out.diagnostics.mode == "maintenance", "the 1 Hz record carries the same mode as its heartbeat"
    assert servo.update().mode is None, "still faulted: nothing published"
    driver.next["fault"] = 0
    assert (servo.update().mode, servo.state.sm_state) == ("operational", "ready"), "cleared: ready again"
    asked = servo.update(request=request("get_status"))
    assert asked.mode == "operational", "a get_status answers even when nothing changed"


def test_lifecycle_mode_and_activity_each_have_their_own_port_published_when_they_change():
    """Zach, 2026-12-12 (PEP 0010, superseding 0009's one message): "Who reads the mode and lifecycle? I feel that
    actually other machines reach that. wheres no other machines should be reading the diagonsitics which are design for
    humans ... ok lifecycle, mode, activity, dx each get their own port". Each goes out only when it changes."""
    driver = RecordingServo()
    servo = pt.ServoComponent(driver=driver)
    first = servo.update()
    assert (first.lifecycle, first.mode, first.activity.activity) == ("active", "operational", "idle")
    assert type(first.mode) is str and first.mode == Mode.OPERATIONAL, "a plain word, a Mode member's value"
    assert first.activity.path == servo.diagnostic_path()

    servo.set_activity(Activity.RUNNING, "homing.j2", "homing J2, 3 of 5", joint="j2", step=3)
    out = servo.update()
    assert (out.lifecycle, out.mode) == (None, None), "lifecycle and mode did not change: not sent"
    assert out.activity.where == "running homing.j2"
    assert (out.activity.message, out.activity.values) == ("homing J2, 3 of 5", {"joint": "j2", "step": "3"})
    assert servo.update().activity is None, "nothing moved: nothing published"
    servo.set_activity("running", "homing.j2", "homing J2, 4 of 5", joint="j2", step=4)  # its word works too
    assert servo.update().activity.message == "homing J2, 4 of 5", "its own detail changed: published"

    driver.next["fault"] = 33
    out = servo.update()
    assert (out.lifecycle, out.mode) == (None, "maintenance") and servo.state.sm_state == "faulted"
    assert out.activity.where == "failed homing.j2", "left operational mid-task: it failed"
    assert out.activity.message == "interrupted: maintenance.faulted"

    asked = servo.update(request=request("get_status"))
    assert (asked.lifecycle, asked.mode, asked.activity.activity) == ("active", "maintenance", "failed"), \
        "get_status re-sends all three"
    held = servo.status
    assert held.where == "active / maintenance.faulted / failed homing.j2", "the three, held as one ComponentStatus"


class RezeroingServo(RecordingServo):
    """A servo with one utility, `rezero`, that reports what it did."""

    def run(self, name, *, dry_run=False):
        if name != "rezero":
            return super().run(name, dry_run=dry_run)
        self.ran.append(name)
        return types.SimpleNamespace(name=name, ok=True, message="J1 zero moved by 0.4 deg", dry_run=dry_run,
                                     values={"offset_deg": 0.4})


def test_a_utility_the_component_runs_sets_its_activity():
    servo = pt.ServoComponent(driver=RezeroingServo())
    servo.update()
    dry = servo.update(request=request("rezero", dry_run=True))
    assert dry.activity is None, "a dry run did nothing: the activity is unchanged"
    out = servo.update(request=request("rezero"))
    assert out.activity.where == "succeeded rezero"
    assert (out.activity.message, out.activity.values) == ("J1 zero moved by 0.4 deg", {"offset_deg": "0.4"})
    unknown = servo.update(request=request("no_such_utility"))
    assert unknown.response.status == "refused" and unknown.activity is None, "an unknown name ran nothing"


def test_activity_is_the_standard_vocabulary():
    servo = pt.ServoComponent(driver=RecordingServo())
    with pytest.raises(ValueError, match="idle"):
        servo.set_activity("homing")
    servo.set_activity(Activity.SUCCEEDED)
    assert servo.state.activity == "succeeded" and type(servo.state.activity) is str, "State keeps the plain word"


class KeepWords(lk.Component):
    """Every word one str port sent, in order (one In each: two optional Ins on one reader do not drain alike)."""

    value = lk.In(str, queue=256)

    def activate(self):
        self.values = []

    def forward(self, value):
        self.values.append(value)


class KeepRecords(KeepWords):
    value = lk.In("std/DiagnosticRecord", queue=256)


def test_a_deactivated_component_still_says_where_it_is_and_keeps_its_heartbeat():
    """like_keras A88: forward stops while inactive, runtime_report keeps coming ~1 Hz; the machine steps there on the
    lifecycle row, so the lifecycle and mode ports say inactive / maintenance and the dx record keeps beating."""
    import time

    with lk.System(f"cell_{uuid.uuid4().hex[:8]}") as cell:
        servo = pt.ServoComponent(driver=RecordingServo())
        lifecycle, mode, beats = KeepWords(), KeepWords(), KeepRecords()
        lifecycle(value=servo.lifecycle)
        mode(value=servo.mode)
        beats(value=servo.diagnostics)
    deployment = lk.Deployment(cell)
    deployment.place(cell.servo, hz=50)
    deployment.place(cell.lifecycle, cell.mode, cell.beats, hz=200)
    deployment.start()
    try:
        time.sleep(1.5)
        assert (lifecycle.values[-1], mode.values[-1]) == ("active", "operational"), (lifecycle.values, mode.values)
        deployment.lifecycle.set(cell.servo, "deactivate")
        time.sleep(2.5)
        assert (lifecycle.values[-1], mode.values[-1]) == ("inactive", "maintenance"), (lifecycle.values, mode.values)
        assert servo.state.sm_state == "inactive"
        assert beats.values[-1].mode == "maintenance", "the dx heartbeat keeps beating, for people"
        assert lifecycle.values.count("inactive") == 1, "lazy: said once, not every report"
        deployment.lifecycle.set(cell.servo, "activate")
        time.sleep(1.5)
        assert (lifecycle.values[-1], mode.values[-1]) == ("active", "operational"), (lifecycle.values, mode.values)
    finally:
        deployment.stop()
