"""The robot's part components: like_keras components on one set of standard ports, a driver inside each.

Moved from like_keras (tests/test_part_type_components.py, like_keras 600620e) with the classes, 2026-12-10
(docs/peps/0002). Zach: "so yes I want these componients and more general theya re just all like PartComponents or
something.. Like all components I think in our robotic system basically have the same ports"; "like_keras 100%
shouldn't import robot_models like keras is indepdent package".

What these tests hold `robot_components` to:
- `PartComponent(lk.Component)` is the base of `ServoComponent`, `CameraComponent` and `RgbdCameraComponent`, and every
  one exposes the same standard ports (set_config, request in; current_state, current_config, diagnostics, status, response
  out; an actuator adds set_state), typed with exactly robot_models' SERVO / CAMERA_RGB / CAMERA_RGBD types;
- drivers are interchangeable: the same class, identical port types, the same script, on robot_models' generic driver
  (GenericServo, GenericCamera: the reference), the moteus firmware twin, the RealSense twin and the OBSBOT twin;
- the driver's own calls still pass robot_models' conformance suite when every read, command and configure goes
  THROUGH the component (`ThroughServo`);
- diagnostics are computed in the component from the driver's state, by pure rules callable from a script;
- the component reaches the driver only through its Protocol (no back doors).

Twins only: no device is opened (BAM_LANE_NO_DEVICES=1). Driver sources go on sys.path here; a driver checkout that is
missing skips its rows.

    env -u VIRTUAL_ENV /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- \
        uv run --directory /home/bam/robot_components pytest -q tests/test_part_components.py
"""

from __future__ import annotations

import dataclasses
import importlib.util
import json
import math
import os
import pathlib
import sys
import uuid

import numpy as np
import pytest

os.environ.setdefault("BAM_LANE_NO_DEVICES", "1")
HOME = pathlib.Path.home()
SOURCES = {
    "driver_moteus": pathlib.Path(os.environ.get("DRIVER_MOTEUS_SRC", HOME / "driver_moteus")) / "src",
    "driver_realsense": pathlib.Path(os.environ.get("DRIVER_REALSENSE_SRC", HOME / "driver_realsense")) / "src",
    "driver_obsbot": pathlib.Path(os.environ.get("DRIVER_OBSBOT_SRC", HOME / "driver_obsbot")) / "src",
}
for source in SOURCES.values():
    if source.is_dir() and str(source) not in sys.path:
        sys.path.insert(0, str(source))

import like_keras as lk
from like_keras.component import type_name
from robot_msgs.control import ServoCommand, ServoSettings, ServoState
from robot_msgs.interaction import CommandRequest
from robot_msgs.sensor import CameraInfo, CameraSettings, Image, RgbdFrame
from robot_msgs.std import DiagnosticRecord, Header

import robot_components as pt
from robot_diagnostics import Limits
import robot_models.interfaces as rm
from robot_models.interfaces.camera_model import camera_model_part
from robot_models.interfaces.conformance import Case, run_case
from robot_models.interfaces.generic import GenericCamera, GenericServo
from robot_models.interfaces.joint_model import joint_model_part
from robot_models.joint_model import RigidJointModel
from robot_models.sensors.camera_model import IdealScene, PinholeCameraModel

FACILITY = ("log", "health", "metrics")


def unique(prefix: str) -> str:
    return f"{prefix}_{uuid.uuid4().hex[:8]}"


def needs(package: str):
    return pytest.mark.skipif(importlib.util.find_spec(package) is None, reason=f"{package} is not on this machine")


# ---------------------------------------------------------------------------------------------------- the drivers


def generic_servo(name: str = "hinge") -> GenericServo:
    """robot_models' generic driver (the reference): an ideal firmware on a rigid joint model."""
    return GenericServo(name, model=joint_model_part(RigidJointModel(), name=name))


def moteus_twin(name: str = "hinge"):
    """driver_moteus' firmware twin, exactly as its own rulers build it (tests/test_driver_rulers.py)."""
    from driver_moteus import MoteusConfig, MoteusPidConfig
    from driver_moteus import RigidJointModel as MoteusRigid
    from driver_moteus.part import MoteusServoPart

    pid = MoteusPidConfig(kp=200.0, ki=0.0, kd=4.0, ilimit=0.0)
    return MoteusServoPart(name, MoteusConfig(pid=pid), model=MoteusRigid(inertia_kg_m2=0.01, damping_nm_s_rad=0.05))


def generic_camera(kind: str = "rgbd", name: str = "front_camera") -> GenericCamera:
    """robot_models' generic driver for a camera, over the ideal pinhole and the test card."""
    return GenericCamera(name, model=camera_model_part(PinholeCameraModel.ideal(), IdealScene(), name=name), kind=kind)


def realsense_twin(name: str = "front_camera"):
    from driver_realsense import FirmwareTwin
    from driver_realsense import IdealScene as RealsenseScene
    from driver_realsense.part import RealSenseCameraPart

    return RealSenseCameraPart(name, FirmwareTwin(RealsenseScene(depth_m=0.5)))


def obsbot_twin():
    from driver_obsbot.spec import twin_part

    return twin_part()


def obsbot_spec_case():
    from driver_obsbot.spec import SPEC

    return SPEC.case()


SERVO_DRIVERS = [
    pytest.param(generic_servo, id="generic"),
    pytest.param(moteus_twin, id="moteus_twin", marks=needs("driver_moteus")),
]
CAMERA_DRIVERS = [
    pytest.param(lambda: generic_camera("rgbd"), id="generic_rgbd"),
    pytest.param(lambda: generic_camera("rgb"), id="generic_rgb"),
    pytest.param(realsense_twin, id="realsense_twin", marks=needs("driver_realsense")),
    pytest.param(obsbot_twin, id="obsbot_twin", marks=needs("driver_obsbot")),
]
RGBD_DRIVERS = [
    pytest.param(lambda: generic_camera("rgbd"), id="generic_rgbd"),
    pytest.param(realsense_twin, id="realsense_twin", marks=needs("driver_realsense")),
]


def ports_of(cls: type) -> dict[str, tuple[bool, str]]:
    return {name: (port.output, type_name(port.type)) for name, port in cls._lk_ports.items() if name not in FACILITY}


# ---------------------------------------------------------------------------------------------------- the classes


def test_each_part_type_is_a_part_component_with_typed_robot_msgs_ports():
    assert issubclass(pt.RobotComponent, lk.Component) and issubclass(pt.PartComponent, pt.RobotComponent)
    for cls in (pt.ServoComponent, pt.CameraComponent, pt.RgbdCameraComponent):
        assert issubclass(cls, pt.PartComponent)
    assert issubclass(pt.RgbdCameraComponent, pt.CameraComponent)
    assert ports_of(pt.ServoComponent) == {
        "set_state": (False, "control/ServoCommand"),
        "set_config": (False, "control/ServoSettings"),
        "request": (False, "interaction/CommandRequest"),
        "control": (False, "python:builtins.bool"),
        "current_state": (True, "control/ServoState"),
        "current_config": (True, "control/ServoSettings"),
        "diagnostics": (True, "std/DiagnosticRecord"),
        "status": (True, "python:builtins.str"),
        "response": (True, "interaction/UserResponse"),
    }
    camera = {
        "set_config": (False, "sensor/CameraSettings"),
        "request": (False, "interaction/CommandRequest"),
        "control": (False, "python:builtins.bool"),
        "current_state": (True, "sensor/Image"),
        "current_config": (True, "sensor/CameraSettings"),
        "diagnostics": (True, "std/DiagnosticRecord"),
        "status": (True, "python:builtins.str"),
        "response": (True, "interaction/UserResponse"),
        "camera_info": (True, "sensor/CameraInfo"),
    }
    assert ports_of(pt.CameraComponent) == camera
    assert ports_of(pt.RgbdCameraComponent) == {**camera, "depth": (True, "sensor/Image")}


class Planner(pt.RobotComponent):
    """A software robot component: no driver, the same standard ports. It plans a hold at the newest joint state."""

    joint_state = lk.In(ServoState, optional=True)
    current_state = lk.Out(ServoCommand)

    def step(self, inputs, publish, *, changed):
        seen = inputs["joint_state"]
        if seen is None:
            return {"current_state": None}, ("warn", "NoInput", "no joint state yet"), None
        plan = ServoCommand(name=seen.name, position=np.array(seen.position), header=Header(stamp=self.now()))
        return {"current_state": plan}, None, None


PART_COMPONENTS = [pt.ServoComponent, pt.CameraComponent, pt.RgbdCameraComponent]
ACTUATORS = {pt.ServoComponent}


@pytest.mark.parametrize("cls", [*PART_COMPONENTS, Planner], ids=lambda cls: cls.__name__)
def test_every_robot_component_exposes_the_same_standard_ports(cls):
    """Zach, 2026-12-10: "all components I think in our robotic system basically have the same ports"; "all the
    components in the system wether hardware or software kinda look the same from the outside". The standard names,
    in the standard order, on every part type and on a software component; an actuator part adds set_state; lk's
    facility ports come free."""
    ins, outs = cls._lk_ins, cls._lk_outs
    assert ins[:len(pt.STANDARD_INPUTS)] == pt.STANDARD_INPUTS
    assert outs[:len(pt.STANDARD_OUTPUTS)] == pt.STANDARD_OUTPUTS
    assert ("set_state" in ins) == (cls in ACTUATORS)
    if issubclass(cls, pt.PartComponent):  # a part's only other input is set_state; software has its own inputs
        assert set(ins) - set(pt.STANDARD_INPUTS) <= set(pt.ACTUATOR_INPUTS)
    assert all(name in cls._lk_ports for name in FACILITY), "log, health and metrics: lk.Component's own"
    for name in pt.STANDARD_OUTPUTS:  # one type per standard port that is not the part type's own message
        if name in ("diagnostics", "status", "response"):
            assert type_name(cls._lk_ports[name].type) == type_name(pt.RobotComponent._lk_ports[name].type), name


def test_a_software_component_answers_the_standard_ports_without_a_driver():
    planner = Planner()
    first = planner.update()
    assert first.current_state is None and first.diagnostics.code == "NoInput" and first.status == "operational"
    assert first.current_config == Planner.Config(), "a software component's config is its Config"
    seen = ServoState(name=("j1",), position=np.array([0.3]), header=Header(stamp=1.0))
    out = planner.update(joint_state=seen, request=request("get_config"))
    assert float(out.current_state.position[0]) == 0.3 and out.diagnostics.level == "ok"
    assert out.current_config == Planner.Config() and out.response.status == "done"
    out = planner.update(set_config=Planner.Config(dx_period_s=9.0))
    assert "no live set_config" in planner.state.refusal, "refused, held, never raised"
    assert planner.update(request=request("identify")).response.status == "refused"


def test_the_ports_are_robot_models_outside_contract_types():
    """The conformance surface: each port carries exactly the type robot_models' contract names for that surface."""
    servo = pt.ServoComponent._lk_ports
    assert type_name(servo["set_state"].type) == type_name(rm.SERVO.command_type)
    assert type_name(servo["current_state"].type) == type_name(rm.SERVO.read_type)
    assert type_name(servo["current_config"].type) == type_name(rm.SERVO.settings_type)
    assert type_name(servo["set_config"].type) == type_name(rm.SERVO.settings_type)
    camera = pt.RgbdCameraComponent._lk_ports
    assert type_name(camera["current_state"].type) == type_name(rm.CAMERA_RGB.read_type)
    assert type_name(camera["current_config"].type) == type_name(rm.CAMERA_RGBD.settings_type)
    assert rm.CAMERA_RGBD.read_type is RgbdFrame  # an RGBD read is split into its two Images, both robot_msgs Image
    assert pt.CameraComponent._lk_ports.keys() <= camera.keys()


def test_the_driver_protocol_is_the_part_outside_minus_diagnostics():
    """The driver protocol is robot_models' PEP 0005 part surface, and leaves diagnostics out on purpose: the component
    computes them."""
    for call in ("read", "command", "settings", "configure", "status", "utilities", "run"):
        assert hasattr(pt.ServoDriver, call)
    for call in ("read", "camera_info", "settings", "configure", "status", "utilities", "run"):
        assert hasattr(pt.CameraDriver, call)
    assert not hasattr(pt.ServoDriver, "diagnostics") and not hasattr(pt.CameraDriver, "diagnostics")
    assert isinstance(generic_servo(), pt.ServoDriver)
    assert isinstance(generic_camera(), pt.CameraDriver)


def test_a_driver_missing_a_call_is_refused_at_activate_naming_the_call():
    class NoCommand:
        name = "j1"

        def status(self): ...

        def utilities(self): ...

        def run(self, name, *, dry_run=False): ...

        def read(self): ...

        def settings(self): ...

        def configure(self, changes): ...

    servo = pt.ServoComponent(driver=NoCommand())
    with pytest.raises(TypeError, match=r"\['command'\]"):
        servo.update()


def test_a_component_without_a_driver_is_refused_at_activate():
    with pytest.raises(RuntimeError, match="driver="):
        pt.ServoComponent().update()


# ---------------------------------------------------------------------------------------------------- conformance


class ThroughServo:
    """robot_models' servo outside, answered THROUGH a ServoComponent: every read, command, configure and utility is
    one `update()` of the component, never a call on the driver. Only `status` and `close` (lifecycle, no port) go to
    the driver. A refusal the component held is raised again, as robot_models' outside does (ValueError, TypeError,
    KeyError for an unknown utility)."""

    def __init__(self, component):
        self.component, self.driver = component, component.driver
        self.name, self.simulated = self.driver.name, getattr(self.driver, "simulated", True)
        self.settings_type = getattr(self.driver, "settings_type", None)
        self.period_s = getattr(self.driver, "period_s", None)

    def _step(self, **inputs):
        out = self.component.update(**inputs)
        refusal = self.component.state.refusal
        if refusal:
            kind = refusal.split(":", 2)[1].strip() if refusal.count(":") >= 2 else "ValueError"
            raise {"TypeError": TypeError, "KeyError": KeyError}.get(kind, ValueError)(refusal)
        return out

    def _held(self, name):
        if getattr(self.component.state, name) is None:
            self._step()
        return getattr(self.component.state, name)

    def read(self):
        return self._step().current_state

    def command(self, command):
        self._step(set_state=command)

    def settings(self):
        return self._held("current_config")

    def configure(self, changes):
        self._step(set_config=changes)
        return self.component.state.current_config

    def diagnostics(self):
        return self._held("diagnostics")

    def utilities(self):
        return self.driver.utilities()

    def run(self, name, *, dry_run=False):
        response = self._step(request=request(name, dry_run=dry_run)).response
        if response.status != "done":
            raise KeyError(response.text)
        return utility_result(response)

    def status(self):
        return self.driver.status()

    def close(self):
        self.driver.close()


class ThroughCamera(ThroughServo):
    """The same, for a camera: no command(), a `kind`, camera_info(); an RGBD read is put back together."""

    command = None

    def __init__(self, component):
        super().__init__(component)
        self.kind = self.driver.kind

    def read(self):
        out = self._step()
        if isinstance(self.component, pt.RgbdCameraComponent):
            return RgbdFrame(color=out.current_state, depth=out.depth, header=out.current_state.header)
        return out.current_state

    def camera_info(self):
        return self._held("camera_info")


def utility_result(response) -> rm.UtilityResult:
    """robot_models' UtilityResult read back from a component's "done" utility response (meta: utility, ok, dry_run,
    value.<key>, JSON), so the conformance suite's run() check sees what the driver returned."""
    meta = response.header.meta
    values = {key[len("value."):]: json.loads(value) for key, value in meta.items() if key.startswith("value.")}
    return rm.UtilityResult(meta["utility"], json.loads(meta["ok"]), response.text,
                            dry_run=json.loads(meta["dry_run"]), values=values)


def request(verb: str, *, dry_run: bool = False, request_id: str = "r1") -> CommandRequest:
    return CommandRequest(header=Header(stamp=0.0), request_id=request_id, source="test", text=verb, verb=verb,
                          args=(1.0,) if dry_run else ())


def conformance_failures(case: Case) -> list[str]:
    return [f"{o.check}: {o.detail}" for o in run_case(case) if o.result == "fail"]


@pytest.mark.parametrize("make", SERVO_DRIVERS)
def test_a_servo_driver_passes_conformance_through_the_component(make):
    """The existing ruler (robot_models' conformance suite) on the servo, every read/command/configure through the
    component: the component forwards and changes nothing a driver answers."""
    assert not conformance_failures(Case("driver alone", rm.SERVO, make=make))
    through = Case("through ServoComponent", rm.SERVO, make=lambda: ThroughServo(pt.ServoComponent(driver=make())))
    assert not conformance_failures(through)


@pytest.mark.parametrize("make", CAMERA_DRIVERS)
def test_a_camera_driver_passes_conformance_through_the_component(make):
    driver = make()
    contract = rm.CAMERA_RGBD if driver.kind == "rgbd" else rm.CAMERA_RGB
    driver.close()
    component = pt.RgbdCameraComponent if driver.kind == "rgbd" else pt.CameraComponent
    # WHY the driver's own change/refused when it ships a spec: the OBSBOT's exposure is inactive under auto exposure,
    # so the suite's derived change is refused by the real camera too (driver_obsbot.spec names the one it accepts)
    spec = obsbot_spec_case() if make is obsbot_twin else None
    extra = {"change": spec.change, "refused": spec.refused} if spec is not None else {}
    assert not conformance_failures(Case("driver alone", contract, make=make, **extra))
    through = Case(f"through {component.__name__}", contract, make=lambda: ThroughCamera(component(driver=make())),
                   **extra)
    assert not conformance_failures(through)


# ---------------------------------------------------------------------------------------------------- swapping drivers


TARGET_RAD = 0.05


def drive_to_target(servo: pt.ServoComponent, steps: int = 300) -> ServoState:
    out = None
    for _ in range(steps):
        name = servo.driver.name
        out = servo.update(set_state=ServoCommand(name=(name,), position=np.array([TARGET_RAD]), velocity=np.zeros(1)))
    return out.current_state


@needs("driver_moteus")
def test_the_same_servo_component_runs_the_generic_driver_and_the_moteus_twin():
    components = [pt.ServoComponent(driver=generic_servo()), pt.ServoComponent(driver=moteus_twin())]
    assert type(components[0]) is type(components[1]) is pt.ServoComponent
    for component in components:
        state = drive_to_target(component)
        assert isinstance(state, ServoState) and state.name == ("hinge",)
        assert float(state.position[0]) == pytest.approx(TARGET_RAD, abs=2e-3), type(component.driver).__name__
        assert component.state.current_state is state, "the component holds the last state it forwarded"
        assert component.state.diagnostics.level == "ok", component.state.diagnostics


@pytest.mark.parametrize("make", CAMERA_DRIVERS)
def test_the_same_camera_component_runs_every_camera_driver(make):
    camera = pt.CameraComponent(driver=make())
    out = camera.update()
    assert isinstance(out.current_state, Image) and out.current_state.data.ndim == 3 and out.current_state.data.shape[2] == 3
    assert isinstance(out.camera_info, CameraInfo) and isinstance(out.current_config, CameraSettings)
    # WHY warn on the first read (robot_diagnostics 0.2.0): one stamp is no frame rate yet, and a check that cannot judge
    # is never ok; the second read judges it
    assert isinstance(out.diagnostics, DiagnosticRecord), out.diagnostics
    assert (out.diagnostics.level, out.diagnostics.code) == ("warn", "FrameRate.NoIntervals"), out.diagnostics
    out = camera.update()
    assert out.diagnostics.level == "ok", out.diagnostics
    assert out.camera_info is None and out.current_config is None, "optics and settings publish when they may have changed"
    assert camera.state.current_state is out.current_state


@pytest.mark.parametrize("make", RGBD_DRIVERS)
def test_the_rgbd_camera_component_adds_depth(make):
    camera = pt.RgbdCameraComponent(driver=make())
    out = camera.update()
    assert isinstance(out.depth, Image) and out.depth.encoding in ("32FC1", "16UC1") and out.depth.data.ndim == 2


@needs("driver_obsbot")
def test_an_rgb_only_driver_is_refused_by_the_rgbd_component():
    with pytest.raises(TypeError, match="rgbd"):
        pt.RgbdCameraComponent(driver=obsbot_twin()).update()


def test_drivers_swap_with_identical_port_types_in_a_running_system():
    """The wiring is the same whatever driver is inside: one System per driver, the same lines, the same port types."""

    class Commander(lk.Component):
        servo_state = lk.In(ServoState)
        command = lk.Out(ServoCommand)

        def activate(self):
            self.seen = []

        def forward(self, servo_state):
            if servo_state is not None:
                self.seen.append(servo_state)
            return ServoCommand(name=("hinge",), position=np.array([TARGET_RAD]), velocity=np.zeros(1))

    makers = [generic_servo] + ([moteus_twin] if importlib.util.find_spec("driver_moteus") else [])
    port_types = []
    for make in makers:
        with lk.System(unique("cell")) as cell:
            commander, servo = Commander(), pt.ServoComponent(driver=make())
            servo_out = servo(set_state=commander.command)
            commander(servo_state=servo_out.current_state)
        port_types.append(ports_of(type(cell.servo)))
        deployment = lk.Deployment(cell)
        deployment.place(cell.commander, hz=100)  # a group each: the loop between them crosses a group boundary
        deployment.place(cell.servo, hz=200)
        deployment.start(until=1.0)
        deployment.stop()
        assert commander.seen and float(commander.seen[-1].position[0]) == pytest.approx(TARGET_RAD, abs=5e-3)
    assert all(types == port_types[0] for types in port_types)


# ---------------------------------------------------------------------------------------------------- diagnostics


class StateOnlyServo:
    """A driver that provides state and the protocol's calls, and no diagnostics(). Its next read is whatever the test
    sets. (In like_keras it also had no status(), utilities() or run(): the protocol now names them, no getattr.)"""

    simulated = True

    def __init__(self, name="j1"):
        self.name, self.commands, self.stamp = name, [], 0.0
        self.next = dict(position=0.0, velocity=0.0, effort=0.0, temperature=30.0, fault=0)
        self._settings = ServoSettings(max_effort=2.0, max_velocity=3.0, watchdog_timeout=0.1)

    def read(self):
        self.stamp += 0.01
        values = self.next
        return ServoState(name=(self.name,), position=np.array([values["position"]]),
                          velocity=np.array([values["velocity"]]), effort=np.array([values["effort"]]),
                          temperature=np.array([values["temperature"]]), fault=np.array([values["fault"]]),
                          header=Header(stamp=self.stamp))

    def command(self, command):
        self.commands.append(command)

    def status(self):
        return "operational"

    def utilities(self):
        return ()

    def run(self, name, *, dry_run=False):
        raise KeyError(f"{name!r} is not a utility of {self.name!r}")

    def settings(self):
        return self._settings

    def configure(self, changes):
        if changes.max_effort is not None and changes.max_effort > 5.0:
            raise ValueError(f"max_effort={changes.max_effort} is above its limit 5.0")
        self._settings = ServoSettings(max_effort=changes.max_effort or self._settings.max_effort,
                                       max_velocity=self._settings.max_velocity,
                                       watchdog_timeout=self._settings.watchdog_timeout)
        return self._settings


class ClockedServo(pt.ServoComponent):
    """A ServoComponent whose diagnostics clock the test holds (eager update() has none; the component uses wall time)."""

    def dx_clock(self):
        return self.__dict__["clock"]


def diagnosed_after(values: dict, reads: int = 2):
    """A fresh component whose driver reads `values` `reads` times: its last diagnostics record. WHY fresh per row
    (robot_diagnostics 0.2.0): a condition stays in the 10 s window, so one component walked through every condition
    would report the first one all along."""
    driver = StateOnlyServo()
    driver.next.update(values)
    servo = pt.ServoComponent(driver=driver)
    for _ in range(reads):
        out = servo.update()
    return out.diagnostics


def test_diagnostics_are_computed_in_the_component_from_the_drivers_state():
    driver = StateOnlyServo()
    assert not hasattr(driver, "diagnostics")
    servo = pt.ServoComponent(driver=driver)
    out = servo.update()
    assert (out.diagnostics.level, out.diagnostics.code) == ("warn", "Rate.NoIntervals"), "one stamp is no rate yet"
    out = servo.update()
    assert out.diagnostics.level == "ok" and out.diagnostics.path == driver.name
    assert (diagnosed_after({"fault": 33}).level, diagnosed_after({"fault": 33}).code) == ("error", "ServoFault.33")
    assert diagnosed_after({"temperature": 95.0}).code == "Temperature.MaxAboveErrorLimit"
    assert diagnosed_after({"effort": 1.99}).code == "Saturation.AboveWarnLimit"
    assert diagnosed_after({"velocity": 4.0}).code == "Overspeed.AboveWarnLimit"
    assert diagnosed_after({}).level == "ok"


def test_a_stale_state_is_diagnosed_by_the_component():
    driver = StateOnlyServo()
    servo = ClockedServo(driver=driver)
    driver.read = lambda: ServoState(name=("j1",), position=np.zeros(1), header=Header(stamp=1.0))
    codes = []
    for step in range(5):  # 20 ms apart on the component's clock; the stamp never moves
        servo.__dict__["clock"] = 100.0 + 0.02 * step
        codes.append(servo.update().diagnostics.code)
    assert "Stamp.AboveWarnLimit" not in codes[:3] and codes[-1] == "Stamp.AboveWarnLimit", codes


def test_the_component_health_mirrors_its_diagnostics():
    """lk's `health` is set from `diagnostics` every step, both ways: error with the fault, a warning while the cleared
    fault is still in the window, ok once it has left."""
    driver = StateOnlyServo()
    servo = ClockedServo(driver=driver)
    servo.__dict__["clock"] = 100.0
    driver.next["fault"] = 7
    out = servo.update()
    assert out.diagnostics.level == "error"
    assert servo._lk.own == ("error", "ServoFault.7"), "the health facility reads the diagnostics' level and code"
    driver.next["fault"] = 0
    servo.__dict__["clock"] = 100.02
    out = servo.update()
    assert out.diagnostics.level == "warn" and servo._lk.own == ("warn", out.diagnostics.code)
    servo.__dict__["clock"] = 111.0
    servo.update()
    assert servo._lk.own == ("ok", "")


def test_a_system_health_walk_never_reads_a_failing_part_as_ok():
    """Running: the `health` facility port a system-wide walk listens on carries the failing part's error (the
    dispatcher's rule, 2026-12-10: health is derived from the robot diagnostics port)."""

    class HealthWatch(lk.Component):
        servo_health = lk.In(DiagnosticRecord, optional=True)

        def activate(self):
            self.seen = []

        def forward(self, servo_health):
            if servo_health is not None:
                self.seen.append((servo_health.level, servo_health.code))

    driver = StateOnlyServo()
    driver.next["fault"] = 33
    with lk.System(unique("cell")) as cell:
        servo, watch = pt.ServoComponent(driver=driver), HealthWatch()
        servo_out = servo()
        watch(servo_health=servo_out.health)
    deployment = lk.Deployment(cell)
    deployment.place(cell.servo, hz=50)
    deployment.place(cell.watch, hz=50)
    deployment.start(until=2.5)
    deployment.stop()
    assert watch.seen, "no health record reached the watcher"
    assert ("ok", "") not in watch.seen and ("error", "ServoFault.33") in watch.seen, watch.seen


def test_a_refused_configure_is_held_and_logged_never_raised():
    driver = StateOnlyServo()
    servo = pt.ServoComponent(driver=driver)
    out = servo.update(set_config=ServoSettings(max_effort=9.0))
    assert "above its limit" in servo.state.refusal
    assert out.current_config.max_effort == 2.0, "a refused configure publishes what reads back now"
    out = servo.update(set_config=ServoSettings(max_effort=1.0))
    assert servo.state.refusal == "" and out.current_config.max_effort == 1.0


def test_the_diagnostic_rules_are_pure_functions():
    """The rules are each type's spec (pure data) and robot_diagnostics' pure `observe` / `diagnose` over a plain-data
    dx_state (tests/test_cell.py has the full table); was `servo_finding` / `camera_finding` until the cell's
    diagnostics box, then the placeholder `evaluate` until robot_diagnostics 0.2.0 (2026-12-10)."""
    spec = pt.ServoComponent.Config().dx.with_settings(ServoSettings(max_effort=2.0, max_velocity=3.0))

    def rollup(*readings, period=0.02):
        dx_state = pt.initial_state(spec)
        for i, reading in enumerate(readings):
            dx_state = pt.observe(spec, dx_state, reading, 100.0 + period * i)
        return pt.diagnose(spec, dx_state, 100.0 + period * (len(readings) - 1), path="j1")[0]

    def state(stamp=1.0, **values):
        return ServoState(name=("j1",), position=np.zeros(1), velocity=np.array([values.get("velocity", 0.0)]),
                          effort=np.array([values.get("effort", 0.0)]), temperature=np.array([30.0]),
                          fault=np.array([0]), header=Header(stamp=stamp))

    assert rollup(state(1.0), state(1.02)).level == "ok"
    assert rollup(state(1.0, effort=-1.99), state(1.02, effort=-1.99)).code == "Saturation.AboveWarnLimit"
    assert rollup(*[state(1.0)] * 5).code == "Stamp.AboveWarnLimit"
    assert rollup(None).code == "Heartbeat.NoReading"
    camera = pt.CameraComponent.Config().dx
    blank = [Image(data=np.zeros((4, 4, 3), dtype=np.uint8), encoding="rgb8", header=Header(stamp=1.0 + i / 30))
             for i in range(2)]
    dx_state = pt.initial_state(camera)
    for i, frame in enumerate(blank):
        dx_state = pt.observe(camera, dx_state, frame, 100.0 + i / 30)
    assert pt.diagnose(camera, dx_state, 100.0 + 1 / 30)[0].code == "Blank.AboveWarnLimit"


def test_a_driver_that_raises_on_read_is_an_error_diagnostic_not_a_crash():
    driver = StateOnlyServo()

    def broken():
        raise OSError("bus gone")

    driver.read = broken
    out = pt.ServoComponent(driver=driver).update()
    assert out.current_state is None and out.diagnostics.level == "error" and out.diagnostics.code == "ReadFailed"
    assert "bus gone" in out.diagnostics.message


# ---------------------------------------------------------------------------------------------------- boundaries


class Recording(StateOnlyServo):
    """A driver that records every attribute the component reads, and carries extras a back door might reach for."""

    period_s = 0.004
    kind = "rgbd"
    internals = ("bus", "do not touch")

    def __getattribute__(self, name):
        if not name.startswith("__"):
            object.__getattribute__(self, "__dict__").setdefault("_seen", set()).add(name)
        return object.__getattribute__(self, name)


def test_the_component_reaches_the_driver_only_through_its_protocol():
    """No back doors: over a step with every input, the component touched nothing a ServoDriver does not name."""
    driver = Recording()
    servo = pt.ServoComponent(driver=driver)
    servo.update(set_state=ServoCommand(name=("j1",), position=np.zeros(1)), set_config=ServoSettings(max_effort=1.0),
                 request=request("get_config"))
    servo.update(request=request("identify"))
    seen = driver.__dict__["_seen"] - {"_seen", "next", "stamp", "commands", "_settings"}  # its own body's reads
    allowed = {"name", "read", "command", "status", "settings", "configure", "utilities", "run"}
    assert seen <= allowed, f"the component read {sorted(seen - allowed)} off the driver"


def test_a_get_request_publishes_its_port_this_step():
    servo = pt.ServoComponent(driver=StateOnlyServo())
    first = servo.update()
    assert first.current_config is not None and first.status == "operational"
    quiet = servo.update()
    assert quiet.current_config is None and quiet.status is None, "config and status publish when they may have changed"
    asked = servo.update(request=request("get_config"))
    assert asked.current_config is not None and asked.response.status == "done"
    asked = servo.update(request=request("get_status"))
    assert asked.status == "operational" and asked.response.header.meta == {"get": "status"}
    refused = servo.update(request=request("no_such_utility"))
    assert refused.response.status == "refused" and "no_such_utility" in refused.response.text


def test_the_diagnostic_thresholds_are_config_not_constants():
    spec = pt.ServoDiagnostics()
    hot = dataclasses.replace(spec, temperature=dataclasses.replace(spec.temperature, max=Limits.at_most(50.0)))
    servo = pt.ServoComponent(driver=StateOnlyServo(), dx=hot)
    assert servo.config.dx.temperature.max == Limits.at_most(50.0)
    servo.update()
    saturation = servo.dx_spec().saturation  # the caps come from the settings that read back (max_effort 2.0)
    assert saturation is not None and math.isfinite(saturation.above) and saturation.above == pytest.approx(0.98 * 2.0)


def test_a_component_that_drops_commands_fails_the_conformance_suite():
    """The ruler can say no: a ServoComponent that never forwards its command fails robot_models' `command` check."""

    class Deaf(pt.ServoComponent):
        def act(self, inputs):
            return super().act({**inputs, "set_state": None})

    failed = {o.check for o in run_case(Case("deaf", rm.SERVO, make=lambda: ThroughServo(Deaf(driver=generic_servo()))))
              if o.result == "fail"}
    assert "command" in failed
