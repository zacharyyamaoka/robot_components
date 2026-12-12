"""Acceptance: the Milestone 1 parts on the standard robot ports, each inside robot_components' component of its type.

Frozen before the implementation (2026-12-10, "GOAL: Finish Robot Parts (Milestone 1)"); the implementer does not edit it.

- **ConveyorPart** (driver_moteus, CONVEYOR): `ConveyorComponent`, an actuator, so it adds `set_state` (a
  robot_msgs ServoCommand, velocity mode) to RobotComponent's ports, as ServoComponent does.
- **HikrobotPart** (driver_hikrobot, CAMERA_RGB): the existing `CameraComponent`, no new class.
- **ChnspecPart** (driver_chnspec, CAMERA_HYPERSPECTRAL): `HyperspectralCameraComponent(CameraComponent)`, whose
  `current_state` is the spectral cube (robot_drivers' SpectralFrame: robot_msgs has no message for one yet).

For each: its twin (or robot_drivers' Ideal reference) in its component gives `diagnostics.level == "ok"` and its read on
`current_state` after one update, and robot_drivers' D3 ruler (`robot_drivers.component.check_component`) passes with
the driver inside that typed component, not the generated fallback.

Twins only (BAM_LANE_NO_DEVICES=1). Driver sources go on sys.path; a missing checkout (or the `moteus` package the
conveyor's twin wire needs) skips its rows.

    env -u VIRTUAL_ENV /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- \
        uv run --directory /home/bam/robot_components --with moteus pytest -q tests/test_conveyor_and_camera_parts.py
"""

from __future__ import annotations

import importlib.util
import math
import os
import pathlib
import sys

import numpy as np
import pytest

os.environ.setdefault("BAM_LANE_NO_DEVICES", "1")
HOME = pathlib.Path.home()
for package, variable in (("driver_moteus", "DRIVER_MOTEUS_SRC"), ("driver_hikrobot", "DRIVER_HIKROBOT_SRC"),
                          ("driver_chnspec", "DRIVER_CHNSPEC_SRC")):
    source = pathlib.Path(os.environ.get(variable, HOME / package)) / "src"
    if source.is_dir() and str(source) not in sys.path:
        sys.path.insert(0, str(source))

from robot_msgs.control import ServoCommand  # noqa: E402
from robot_msgs.sensor import Image, JointState  # noqa: E402

import robot_components as rc  # noqa: E402
from robot_drivers import CAMERA_HYPERSPECTRAL, CAMERA_RGB, CONVEYOR, IdealCamera, IdealConveyor  # noqa: E402
from robot_drivers.camera import SpectralFrame  # noqa: E402
from robot_drivers.component import check_component, component  # noqa: E402

FACILITY = ("log", "metrics")


def needs(*packages: str):
    missing = [p for p in packages if importlib.util.find_spec(p) is None]
    return pytest.mark.skipif(bool(missing), reason=f"{missing} not on this machine")


def conveyor_twin(**caps):
    from driver_moteus.conveyor import ConveyorPart

    return ConveyorPart("belt", **caps)


def commanding_conveyor_twin():
    return conveyor_twin(read_only=False, max_speed_m_s=0.05, max_accel_m_s2=0.5, max_effort_nm=1.0)


def hikrobot_twin():
    from driver_hikrobot.part import HikrobotConfig, HikrobotPart

    return HikrobotPart("hikrobot_rgb", config=HikrobotConfig(height=32, width=128))


def chnspec_twin():
    from driver_chnspec.part import ChnspecConfig, ChnspecPart

    return ChnspecPart("chnspec_hsi", config=ChnspecConfig(lines=4))


def close(driver) -> None:
    closer = getattr(driver, "close", None)
    if callable(closer):
        closer()


# (make the driver, its contract, the component class name, the type its read publishes on current_state)
PARTS = [
    pytest.param(lambda: IdealConveyor("belt"), CONVEYOR, "ConveyorComponent", JointState, id="ideal_conveyor"),
    pytest.param(conveyor_twin, CONVEYOR, "ConveyorComponent", JointState, id="conveyor_twin",
                 marks=needs("driver_moteus", "moteus")),
    pytest.param(hikrobot_twin, CAMERA_RGB, "CameraComponent", Image, id="hikrobot_twin",
                 marks=needs("driver_hikrobot")),
    pytest.param(lambda: IdealCamera("hsi", "hyperspectral"), CAMERA_HYPERSPECTRAL, "HyperspectralCameraComponent",
                 SpectralFrame, id="ideal_hyperspectral"),
    pytest.param(chnspec_twin, CAMERA_HYPERSPECTRAL, "HyperspectralCameraComponent", SpectralFrame, id="chnspec_twin",
                 marks=needs("driver_chnspec")),
]


def extra_ports(cls: type) -> set[str]:
    """The ports a class adds beyond RobotComponent's standard ones."""
    return {name for name in cls._lk_ports if name not in FACILITY} - set(rc.STANDARD_INPUTS) - set(rc.STANDARD_OUTPUTS)


# ---------------------------------------------------------------------------------------------------- the classes


def test_the_new_types_are_part_components_with_their_extra_ports():
    assert issubclass(rc.ConveyorComponent, rc.PartComponent)
    assert issubclass(rc.HyperspectralCameraComponent, rc.CameraComponent)
    assert extra_ports(rc.ConveyorComponent) == {"set_state"}  # an actuator, as the servo
    assert extra_ports(rc.HyperspectralCameraComponent) == {"camera_info", "compressed"}  # a camera, as the colour one
    assert rc.ConveyorComponent._lk_ports["set_state"].type == "control/ServoCommand"
    assert rc.ConveyorComponent._lk_ports["current_state"].type == "sensor/JointState"
    assert rc.HyperspectralCameraComponent._lk_ports["current_state"].type != "sensor/Image"


# ---------------------------------------------------------------------------------------------------- each part


@pytest.mark.parametrize("make, contract, class_name, read_type", PARTS)
def test_the_part_in_its_component_reads_with_ok_diagnostics_after_one_update(make, contract, class_name, read_type):
    driver = make()
    try:
        part = getattr(rc, class_name)(driver=driver)
        out = part.update()
        assert isinstance(out.current_state, read_type), out.current_state
        assert out.diagnostics is not None and out.diagnostics.level == "ok", out.diagnostics
    finally:
        close(driver)


@pytest.mark.parametrize("make, contract, class_name, read_type", PARTS)
def test_the_robot_drivers_ruler_puts_it_in_its_typed_component_and_passes(make, contract, class_name, read_type):
    driver = make()
    try:
        assert type(component(driver, contract)) is getattr(rc, class_name)
    finally:
        close(driver)
    driver = make()
    try:
        check_component(driver, contract)
    finally:
        close(driver)


# ---------------------------------------------------------------------------------------------------- the conveyor acts


@pytest.mark.parametrize("make", [
    pytest.param(lambda: IdealConveyor("belt"), id="ideal_conveyor"),
    pytest.param(commanding_conveyor_twin, id="conveyor_twin", marks=needs("driver_moteus", "moteus")),
])
def test_set_state_runs_the_belt_at_the_commanded_speed(make):
    driver = make()
    try:
        belt = rc.ConveyorComponent(driver=driver)
        command = ServoCommand(name=("belt",), position=np.array([math.nan]), velocity=np.array([0.04]))
        for _ in range(60):
            out = belt.update(set_state=command)
        assert belt.state.refusal == ""
        assert float(out.current_state.velocity[0]) == pytest.approx(0.04, abs=0.002)
        assert out.diagnostics.level == "ok", out.diagnostics
    finally:
        close(driver)


@needs("driver_moteus", "moteus")
def test_a_read_only_conveyor_refuses_set_state_without_raising():
    driver = conveyor_twin()  # read-only by default
    try:
        belt = rc.ConveyorComponent(driver=driver)
        out = belt.update(set_state=ServoCommand(name=("belt",), position=np.array([math.nan]),
                                                 velocity=np.array([0.04])))
        assert belt.state.refusal.startswith("set_state refused")
        assert isinstance(out.current_state, JointState)
    finally:
        close(driver)


# ---------------------------------------------------------------------------------------------------- kinds are checked


def test_a_camera_component_refuses_a_driver_of_the_wrong_kind():
    with pytest.raises(TypeError, match="hyperspectral"):
        rc.CameraComponent(driver=IdealCamera("hsi", "hyperspectral")).update()
    with pytest.raises(TypeError, match="hyperspectral"):
        rc.HyperspectralCameraComponent(driver=IdealCamera("front", "rgb")).update()
