"""The inside of the cell: Zach's Sep 4 component drawing ("Comopnent is the cell of the system", vault
`Sources/Images/Pasted image 20260904171532.png`), the three boxes this package builds inside RobotComponent:

- **State Machine -> status**: a pure `transition(...)` over robot_msgs std.MODES, fed by the core's error, the
  diagnostics and `control`;
- **(Bool) control**: an enable input; disabled, the component never commands its driver but still reads and diagnoses;
- **diagnostics() -> dx**: per-type specs that are plain frozen data (variables + thresholds), one pure `evaluate`,
  run on a slow cadence (~1 Hz) from the state the component saved.

Zach, Daily Note 2026-12-10: "I guess you can almost have like standard CameraDigaoinstics though etc so then all each
thing needs to do is kinda define the variables for the diagnistics. and then if you want to extend it you can always do
that"; "the standard way I would say is in a component callback on like 1 hz or something you almost trigger it to
like compute".
"""

from __future__ import annotations

import dataclasses
import itertools
import uuid

import like_keras as lk
import numpy as np
import pytest
from robot_msgs.control import ServoCommand, ServoSettings, ServoState
from robot_msgs.interaction import CommandRequest
from robot_msgs.sensor import Image
from robot_msgs.std import DiagnosticRecord, Header
from robot_msgs.std.diagnostic_record import LEVELS, MODES

import robot_components as pt
from robot_components.diagnostics import Limit, Variable, dx_due, evaluate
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
        self._settings = ServoSettings(max_effort=2.0, max_velocity=3.0, watchdog_timeout=0.1)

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
    assert servo.update().status == "operational"
    assert servo.update().status is None, "published on change only"
    driver.read_error = OSError("bus gone")
    out = servo.update()
    assert out.status == "offline" and out.diagnostics.code == "ReadFailed" and out.diagnostics.mode == "offline"
    driver.read_error = None
    assert servo.update().status == "initialization"
    assert servo.update().status == "operational"
    driver.mode = RuntimeError("no answer")
    assert servo.update().status == "offline", "a status() that raises is still offline"
    driver.mode = "maintenance"
    assert servo.update().status == "initialization" and servo.update().status == "maintenance"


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
    out = servo.update(control=False, set_state=hold(), set_config=ServoSettings(max_effort=1.0))
    assert driver.commands == [] and driver.configured == []
    assert "control is disabled" in servo.state.refusal
    assert isinstance(out.current_state, ServoState), "reads still run"
    assert isinstance(out.diagnostics, DiagnosticRecord) and out.diagnostics.level == "ok", "diagnostics still run"
    assert out.status == "maintenance" and out.diagnostics.mode == "maintenance"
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
    assert len(driver.commands) == 1 and out.status == "operational"


# ------------------------------------------------------------------------------------- diagnostics as data


@pytest.mark.parametrize("spec_type", [pt.ServoDiagnostics, pt.CameraDiagnostics, pt.RgbdCameraDiagnostics])
def test_each_spec_is_plain_frozen_data(spec_type):
    spec = spec_type()
    assert dataclasses.is_dataclass(spec) and isinstance(spec, pt.PartDiagnostics)
    with pytest.raises(dataclasses.FrozenInstanceError):
        spec.stale_steps = 9
    assert spec.variables and all(isinstance(variable, Variable) for variable in spec.variables)
    assert spec.limits and all(isinstance(limit, Limit) for limit in spec.limits)
    declared = {variable.name for variable in spec.variables}
    assert {limit.variable for limit in spec.limits} <= declared
    for field in dataclasses.fields(spec):  # data only: numbers, strings and tuples of Variable / Limit
        assert not callable(getattr(spec, field.name)), field.name


def servo_saved(**values):
    reading = ServoState(name=("j1",), position=np.zeros(1), velocity=np.array([values.get("velocity", 0.0)]),
                         effort=np.array([values.get("effort", 0.0)]),
                         temperature=np.array([values.get("temperature", 30.0)]),
                         fault=np.array([values.get("fault", 0)]), header=Header(stamp=1.0))
    return {"reading": None if values.get("none") else reading,
            "settings": ServoSettings(max_effort=2.0, max_velocity=3.0),
            "unchanged_steps": values.get("unchanged_steps", 0)}


@pytest.mark.parametrize("values, code", [
    ({}, None),
    ({"none": True}, "NoState"),
    ({"fault": 33}, "ServoFault.33"),
    ({"temperature": 95.0}, "OverTemperature"),
    ({"unchanged_steps": 3}, "StateStale"),
    ({"effort": -1.99}, "EffortSaturated"),
    ({"velocity": 4.0}, "OverSpeed"),
    ({"fault": 7, "temperature": 95.0}, "ServoFault.7"),
])
def test_evaluate_is_a_pure_function_of_the_spec_and_the_saved_state(values, code):
    finding = evaluate(pt.ServoDiagnostics(), servo_saved(**values))
    assert (finding[1] if finding else None) == code


def test_angular_values_are_shown_in_degrees():
    level, code, message = evaluate(pt.ServoDiagnostics(), servo_saved(velocity=4.0))
    assert code == "OverSpeed" and "deg/s" in message and "rad" not in message
    assert "229" in message, message  # 4 rad/s = 229.2 deg/s


def test_camera_specs():
    blank = Image(data=np.zeros((4, 4, 3), dtype=np.uint8), encoding="rgb8", header=Header(stamp=1.0))
    card = Image(data=np.arange(48, dtype=np.uint8).reshape(4, 4, 3), encoding="rgb8", header=Header(stamp=1.0))
    holey = Image(data=np.array([[0.0, 0.0], [0.0, 0.5]], dtype=np.float32), encoding="32FC1", header=Header(stamp=1.0))
    saved = {"image": card, "depth": None, "unchanged_steps": 0}
    assert evaluate(pt.CameraDiagnostics(), saved) is None
    assert evaluate(pt.CameraDiagnostics(), {**saved, "image": blank})[1] == "BlankImage"
    assert evaluate(pt.CameraDiagnostics(), {**saved, "image": None})[1] == "NoFrame"
    assert evaluate(pt.RgbdCameraDiagnostics(), saved)[1] == "NoDepth"
    assert evaluate(pt.RgbdCameraDiagnostics(), {**saved, "depth": holey})[1] == "DepthMostlyInvalid"
    assert evaluate(pt.RgbdCameraDiagnostics(min_valid_depth_fraction=0.2), {**saved, "depth": holey}) is None


@dataclasses.dataclass(frozen=True)
class ColdRoomServoDiagnostics(pt.ServoDiagnostics):
    """A part extends its type's spec: one more threshold, one more limit, the rest inherited."""

    min_temperature_c: float = 5.0
    limits: tuple[Limit, ...] = (*pt.ServoDiagnostics().limits,
                                 Limit("temperature", "UnderTemperature", below="min_temperature_c",
                                       message="{value} is under {limit}"))


def test_a_part_extends_its_types_spec():
    assert evaluate(ColdRoomServoDiagnostics(), servo_saved(temperature=2.0))[1] == "UnderTemperature"
    assert evaluate(ColdRoomServoDiagnostics(), servo_saved(temperature=95.0))[1] == "OverTemperature"
    driver = RecordingServo()
    driver.next["temperature"] = 2.0
    servo = pt.ServoComponent(driver=driver, dx=ColdRoomServoDiagnostics())
    assert servo.update().diagnostics.code == "UnderTemperature"
    replaced = dataclasses.replace(pt.ServoDiagnostics(), max_temperature_c=25.0)
    assert evaluate(replaced, servo_saved())[1] == "OverTemperature", "dataclasses.replace tunes a threshold"


def test_a_spec_naming_an_undeclared_variable_or_threshold_is_refused_when_built():
    with pytest.raises(ValueError, match="no_such_variable"):
        pt.ServoDiagnostics(limits=(Limit("no_such_variable", "Nope", above=1.0),))
    with pytest.raises(ValueError, match="no_such_threshold"):
        pt.ServoDiagnostics(limits=(Limit("temperature", "Nope", above="no_such_threshold"),))


def test_the_component_carries_its_spec_in_config():
    servo = pt.ServoComponent(driver=RecordingServo(), dx=pt.ServoDiagnostics(max_temperature_c=50.0))
    assert servo.config.dx.max_temperature_c == 50.0
    servo.driver.next["temperature"] = 60.0
    assert servo.update().diagnostics.code == "OverTemperature"
    assert isinstance(pt.RgbdCameraComponent.Config().dx, pt.RgbdCameraDiagnostics)
    assert type(pt.CameraComponent.Config().dx) is pt.CameraDiagnostics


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
