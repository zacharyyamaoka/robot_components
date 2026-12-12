"""like_keras CONTRACT §15 A75: the robotics domain declares its own standard ports; the hardware tree lives here.

Zach, 2026-12-10: "the base like keras Component shouldn't declare any ports by default in my view that should be
completely up to the domain. What I am suggesting is a RobotComponent that defines all of the standard ports for the
robotics domain"; "in robotics domain we call health like dx"; "RobotComponent actually 100% needs to [live] in our
domain because we get the robot_msgs and like keras should not depend on robot_msgs!!!".

Committed failing first, read-only for the build that turns it green. What must hold:
- `lk.Component` declares no port; RobotComponent declares the standard robot ports itself (its existing names kept),
  plus `log` and `metrics`; `diagnostics` is the state/health port ("dx");
- a RobotComponent's diagnostics roll up the way lk's health did (CONTRACT §15 A22): an exception in its step is an
  error `Exception` for good, a logged error is `ErrorLogged` until a report period with none, a stale input is
  `InputStale`; the worse of the component's own finding and the runtime's wins, a tie keeps the component's code;
- its `log` port carries every log line as a robot_msgs LogRecord, its `metrics` port the runtime's numbers;
- the hardware tree moved from like_keras.part / like_keras.hardware_interface: `robot_components.hardware.hardware(...)`
  wires and runs in process with twin drivers, and the same script runs attached to a served core.

Twins only: no device is opened (BAM_LANE_NO_DEVICES=1).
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
DRIVER_MOTEUS = pathlib.Path(os.environ.get("DRIVER_MOTEUS_SRC", pathlib.Path.home() / "driver_moteus")) / "src"
if DRIVER_MOTEUS.is_dir() and str(DRIVER_MOTEUS) not in sys.path:
    sys.path.insert(0, str(DRIVER_MOTEUS))

import like_keras as lk  # noqa: E402
import robot_models.interfaces as rm  # noqa: E402
from robot_msgs.control import ServoCommand, ServoState  # noqa: E402
from robot_msgs.interaction import CommandRequest, UserResponse  # noqa: E402
from robot_msgs.sensor import CameraConfig  # noqa: E402
from robot_msgs.std import DiagnosticRecord, Header, LogRecord, Metrics  # noqa: E402

from robot_components import RobotComponent  # noqa: E402


def unique(prefix: str) -> str:
    return f"{prefix}_{uuid.uuid4().hex[:8]}"


# ---------------------------------------------------------------------------------------------------- the ports


def test_the_bare_component_has_no_port_and_robot_component_declares_the_standard_ones():
    assert lk.Component._lk_ports == {}
    ports = {name: port.output for name, port in RobotComponent._lk_ports.items()}
    # `control` (an input) landed on main beside this test, with the cell's state machine (docs/peps/0003)
    assert ports == {"set_config": False, "request": False, "control": False, "current_state": True,
                     "current_config": True, "diagnostics": True, "lifecycle": True, "mode": True, "activity": True, "response": True, "log": True,
                     "metrics": True}
    assert lk.component.type_name(RobotComponent._lk_ports["diagnostics"].type) == "std/DiagnosticRecord"
    assert lk.component.type_name(RobotComponent._lk_ports["log"].type) == "std/LogRecord"
    assert lk.component.type_name(RobotComponent._lk_ports["metrics"].type) == "std/Metrics"


# ---------------------------------------------------------------------------------------------------- the roll-up


class Planner(RobotComponent):
    """A software robot component: its state is the time; it logs an error at 1 s, finds itself hot from 3 s to 4 s (its
    own warn), and its step raises at 6 s. `beat` goes stale when the pulse stops at 4 s."""

    beat = lk.In(float, stale=0.5, optional=True)

    def step(self, inputs, publish, *, changed):
        now = self.now()
        if now >= 6.0:
            raise RuntimeError("boom")
        if now == 1.0:
            self.log.error("refused: the goal is out of reach")
        finding = ("warn", "Hot", "the planner runs hot") if 3.0 <= now < 4.0 else None
        return {"current_state": now}, finding, None


class Pulse(lk.Component):
    beat = lk.Out(float)

    def forward(self):
        return self.now() if self.now() < 4.0 else None


class Keep(lk.Component):
    diagnostics = lk.In(DiagnosticRecord, queue=256)

    def activate(self):
        self.records = []

    def forward(self, diagnostics):
        self.records.append(diagnostics)


class KeepLog(lk.Component):
    log_in = lk.In(LogRecord, queue=256)

    def activate(self):
        self.records = []

    def forward(self, log_in):
        self.records.append(log_in)


class KeepMetrics(lk.Component):
    metrics = lk.In(Metrics, queue=256)

    def activate(self):
        self.records = []

    def forward(self, metrics):
        self.records.append(metrics)


@pytest.fixture(scope="module")
def rolled():
    with lk.System(unique("cell")) as cell:
        pulse, planner = Pulse(), Planner()
        keep, logs, metrics = Keep(), KeepLog(), KeepMetrics()
        planner(beat=pulse.beat)
        keep(diagnostics=planner.diagnostics)
        logs(log_in=planner.log)
        metrics(metrics=planner.metrics)
    deployment = lk.Deployment(cell, realtime=False)
    deployment.place(cell.pulse, cell.planner, hz=1)
    deployment.place(cell.keep, cell.logs, cell.metrics)
    deployment.start(until=9.5)
    deployment.stop()
    return keep.records, logs.records, metrics.records


def codes(records):
    return [(record.level, record.code) for record in records]


def test_diagnostics_start_ok(rolled):
    records, _, _ = rolled
    assert records and (records[0].level, records[0].code) == ("ok", "")


def test_a_logged_error_is_error_logged_until_a_period_without_one(rolled):
    records, _, _ = rolled
    logged = [record for record in records if record.code == "ErrorLogged"]
    assert logged and all(record.level == "error" for record in logged), codes(records)
    assert "out of reach" in logged[0].message
    after = [record for record in records if record.header.stamp >= 2.5 and record.code != "Exception"]
    assert after and all(record.code != "ErrorLogged" for record in after), codes(records)


def test_the_components_own_finding_wins_a_tie(rolled):
    records, _, _ = rolled
    hot = [record for record in records if 3.0 <= record.header.stamp < 4.0]
    assert hot and all((record.level, record.code) == ("warn", "Hot") for record in hot), codes(records)


def test_a_stale_input_is_input_stale_and_never_masked_by_an_ok_finding(rolled):
    records, _, _ = rolled
    stale = [record for record in records if 5.0 <= record.header.stamp < 6.0]
    assert stale and all((record.level, record.code) == ("warn", "InputStale") for record in stale), codes(records)
    assert "beat" in stale[0].stale_inputs


def test_an_exception_in_the_step_is_error_exception_for_good(rolled):
    records, _, _ = rolled
    failed = [index for index, record in enumerate(records) if record.code == "Exception"]
    assert failed, codes(records)
    assert records[failed[0]].level == "error" and "boom" in records[failed[0]].message
    assert all(record.code == "Exception" for record in records[failed[0]:]), codes(records)


def test_every_log_line_is_a_log_record_on_the_log_port(rolled):
    _, logs, _ = rolled
    messages = [record.message for record in logs]
    assert any("out of reach" in message for message in messages), messages
    assert any("boom" in message for message in messages), messages
    assert all(record.path.endswith(".planner") for record in logs)


def test_the_metrics_port_carries_the_runtimes_numbers(rolled):
    _, _, metrics = rolled
    assert metrics, "no metrics record"
    names = set(metrics[-1].names)
    assert {"steps", "step_p50_s", "step_p99_s", "overruns", "input_age_s.beat"} <= names, names


# ---------------------------------------------------------------------------------------------------- the hardware tree


class Comp:
    def __init__(self, id, type, parent, binds=None):
        self.id, self.type, self.parent, self.binds = id, type, parent, binds or {}


class Desc:
    def __init__(self, name, components):
        self.name, self.components = name, components


RD = Desc("two-joint/cell", (
    Comp("cell", "deployment", None),
    Comp("arm", "arm", "cell"),
    Comp("s1", "integrated_servo", "arm", {"joint": "j1"}),
    Comp("s2", "integrated_servo", "arm", {"joint": "j2"}),
    Comp("front_camera", "camera", "cell"),
))


def twin_servo(joint: str):
    """driver_moteus' firmware twin when it is on this machine, else robot_models' ideal servo."""
    if importlib.util.find_spec("driver_moteus") is None:
        return rm.IdealServo(joint, initial_rad=0.2)
    from driver_moteus import MoteusConfig, MoteusPidConfig
    from driver_moteus import RigidJointModel as MoteusRigid
    from driver_moteus.part import MoteusServoPart

    pid = MoteusPidConfig(kp=200.0, ki=0.0, kd=4.0, ilimit=0.0)
    return MoteusServoPart(joint, MoteusConfig(pid=pid), model=MoteusRigid(inertia_kg_m2=0.01, damping_nm_s_rad=0.05))


def parts():
    return {"s1": lambda: rm.IdealServo("j1"), "s2": lambda: twin_servo("j2"),
            "front_camera": lambda: rm.IdealCamera("front_camera", "rgb")}


class Driver(lk.Component):
    TARGET = 0.25

    joint_state = lk.In(ServoState)
    response = lk.In(UserResponse, fresh=True)
    command = lk.Out(ServoCommand)
    request = lk.Out(CommandRequest)

    def activate(self):
        self.states, self.responses, self.asked = [], [], False

    def forward(self, joint_state, response):
        if response is not None:
            self.responses.append(response)
        ask = None
        if joint_state is not None:
            self.states.append(joint_state)
            if not self.asked and abs(float(joint_state.position[0]) - self.TARGET) < 0.01:
                self.asked = True
                ask = CommandRequest(header=Header(stamp=0.0), request_id="drv-1", source="test", text="check_comms",
                                     verb="check_comms", args=())
        name = joint_state.name if joint_state is not None else ("j1",)
        return ServoCommand(name=name, position=np.array([self.TARGET]), velocity=np.zeros(1)), ask


class Tuner(lk.Component):
    settings = lk.In(CameraConfig, fresh=True)
    new_config = lk.Out(CameraConfig)  # WHY not `configure`: like_keras A88 reserves it for the lifecycle hook

    def activate(self):
        self.seen, self.sent = [], False

    def forward(self, settings):
        if settings is not None:
            self.seen.append(settings)
        if self.sent:
            return None
        self.sent = True
        return CameraConfig(exposure_time=0.004)


def script(hw):
    with lk.System(unique("cell")) as cell:
        driver, tuner = Driver(), Tuner()
        j1_out = hw.arm.j1(command=driver.command, utility_request=driver.request)
        driver(joint_state=j1_out.read, response=j1_out.utility_response)
        camera_out = hw.front_camera(set_config=tuner.new_config)
        tuner(settings=camera_out.settings)
    deployment = lk.Deployment(cell)
    deployment.place(cell.driver, cell.tuner, hz=50)
    deployment.place(cell.hw, hz=100)
    deployment.start(until=1.5)
    deployment.stop()
    return driver, tuner


def check(driver, tuner):
    from robot_components.hardware import utility_result

    assert float(driver.states[-1].position[0]) == pytest.approx(Driver.TARGET, abs=0.01)
    done = [response for response in driver.responses if response.request_id == "drv-1"]
    assert done and done[-1].status == "done"
    assert utility_result(done[-1]).name == "check_comms" and utility_result(done[-1]).ok
    assert tuner.seen and tuner.seen[-1].exposure_time == pytest.approx(0.004)


def test_the_hardware_tree_runs_in_process_with_twin_drivers():
    from robot_components.hardware import PartTree, hardware

    hw = hardware(RD, parts(), name=unique("hw"))
    assert isinstance(hw, PartTree) and sorted(hw.arm._children) == ["j1", "j2"]
    for leaf in (hw.arm.j1, hw.arm.j2, hw.front_camera):
        assert {"diagnostics", "log"} <= set(type(leaf)._lk_ports), type(leaf)._lk_ports
        assert not {"health", "metrics"} & set(type(leaf)._lk_ports)
    check(*script(hw))


def test_the_same_script_runs_attached_to_a_served_core():
    from robot_components.hardware import attach_hardware, hardware, part_class, serve_hardware

    core = serve_hardware(hardware(RD, parts(), name=unique("core")))
    core.start()
    try:
        hw = attach_hardware(core.describe()["attach"]["socket"], RD)
        assert type(hw.arm.j1)._lk_ports.keys() == part_class(rm.SERVO)._lk_ports.keys()
        check(*script(hw))
    finally:
        core.stop()


def test_the_attached_hardware_interface_moved_here():
    from robot_components import hardware_interface

    assert callable(hardware_interface.serve_hardware_interface)
    assert callable(hardware_interface.attached_hardware_interface)
    assert hardware_interface.AttachedBackend and hardware_interface.LeaseHeld
