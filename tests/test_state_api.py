"""robot_components wires robot_state_machine's State API v1 (its PEP 0003): every registry component, on its sim
driver, runs a frozen standard machine and feeds it exactly the inputs that type declares, no more, no fewer.

Zach, 2026-12-12: "robot components basically like imports this and then kinda wires them together with the rest of
the stuff there". The machines and what they read live in robot_state_machine; this checks the wiring side only.
"""

from __future__ import annotations

import os

import pytest

os.environ.setdefault("BAM_LANE_NO_DEVICES", "1")

import robot_drivers as rd
from robot_state_machine import api, standard

import robot_components as rc
from robot_components import status

SIM = {
    "servo": lambda: rd.GenericServoDriver("hinge"),
    "camera/rgb": lambda: rd.GenericCameraDriver("front", "rgb"),
    "camera/rgbd": lambda: rd.GenericCameraDriver("front", "rgbd"),
    "camera/hyperspectral": lambda: rd.GenericCameraDriver("hsi", "hyperspectral"),
    "conveyor": lambda: rd.GenericConveyorDriver("belt"),
    "can_bus": lambda: rd.GenericCanBusDriver("can0"),
    "switch/light": lambda: rd.GenericSwitchDriver("lamps"),
}
"""One sim driver per stock RobotComponent class (as tests/test_config_conformance.py builds them). The generated
parts (gripper, encoder, compute, ...) are not RobotComponents and run no machine yet."""

BY_FILE = {kind.machine: kind for kind in api.COMPONENT_TYPES.values()}


def test_status_is_robot_state_machine_standard():
    for name in standard.__all__:
        assert getattr(status, name) is getattr(standard, name), name


@pytest.mark.parametrize("key", sorted(SIM))
def test_each_component_feeds_its_frozen_machine_exactly_its_inputs(key):
    component = rc.component(SIM[key]())
    assert component.machine in BY_FILE, f"{key}: {component.machine} is not a State API v1 machine"
    kind = BY_FILE[component.machine]
    fed = component._machine_inputs(driver_status="operational", diagnostics_level="ok", lifecycle="active")
    assert list(fed) == [item.name for item in kind.all_inputs()], key
    for item in kind.all_inputs():
        assert isinstance(fed[item.name], item.type), (key, item.name, type(fed[item.name]))
        if item.words:
            assert fed[item.name] in item.words, (key, item.name, fed[item.name])
