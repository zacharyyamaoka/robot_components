"""Acceptance: `robot_components.component(driver)` puts any driver inside its part type's component, here, not in
robot_drivers (robot_drivers' `component.py` is now a shim over this).

Frozen before the implementation (2026-12-11); the implementer does not edit it.

Zach, 2026-12-11: "robot component almost has like the registry of robot components that you can add to the system
... everything else is just really kind of like pure functional standard library. And then we only add the
asynchronous stuff ... right at the end". So robot_drivers and every driver_* package are plain Python, and this
package is the only layer that knows like_keras.

- `robot_components.component` and `robot_components.registry.COMPONENT_CLASS` exist; the table is the one
  robot_drivers.component held (contract key -> robot_components class name).
- For EVERY outside robot_drivers declares (its `CONTRACTS`), the Ideal part goes in the same component it went in
  before: its typed class when the key is in the table, else the generated per-contract wrapper
  (`robot_components.hardware.ContractPart`) of that very contract. The oracle is robot_drivers' own rule
  (settings type + a camera's kind over `robot_drivers.CONTRACTS`), written out here, not imported from the shim.
- `contract=` still wins over detection; a driver no outside describes is refused with a TypeError naming `contract=`.
- The registry never imports robot_drivers (tests/test_import_direction.py: robot_drivers is not on the allowlist).
"""

from __future__ import annotations

import os

import pytest

os.environ.setdefault("BAM_LANE_NO_DEVICES", "1")

import robot_drivers as rd  # noqa: E402
from robot_drivers.can_bus import IdealCanBus  # noqa: E402
from robot_msgs.sensor import CameraSettings  # noqa: E402

import robot_components as rc  # noqa: E402

BEFORE = {"servo": "ServoComponent", "conveyor": "ConveyorComponent", "camera/rgb": "CameraComponent",
          "camera/rgbd": "RgbdCameraComponent", "camera/hyperspectral": "HyperspectralCameraComponent",
          "switch/light": "SwitchComponent", "can_bus": "CanBusComponent"}
"""robot_drivers.component.COMPONENT_CLASS as it stood at robot_drivers 0bde280."""

IDEAL = {
    "servo": lambda: rd.IdealServo("hinge"),
    "camera/rgb": lambda: rd.IdealCamera("front", "rgb"),
    "camera/rgbd": lambda: rd.IdealCamera("front", "rgbd"),
    "camera/hyperspectral": lambda: rd.IdealCamera("hsi", "hyperspectral"),
    "gripper": lambda: rd.IdealGripper("claw"),
    "conveyor": lambda: rd.IdealConveyor("belt"),
    "encoder": lambda: rd.IdealEncoder("j1_encoder"),
    "compute": lambda: rd.IdealComputer("pc"),
    "cpu": lambda: rd.IdealCpu(),
    "memory": lambda: rd.IdealMemory(),
    "gpu": lambda: rd.IdealGpu(),
    "fan": lambda: rd.IdealFan(),
    "disk": lambda: rd.IdealDisk(),
    "network_interface": lambda: rd.IdealNetworkInterface(),
    "can_bus": lambda: IdealCanBus("can0"),
    "switch/light": lambda: rd.IdealSwitch("lamps"),
}


def oracle(driver):
    """robot_drivers' contract_of rule, verbatim: settings type, and a camera's kind, over robot_drivers.CONTRACTS."""
    settings_type, kind = type(driver.settings()), getattr(driver, "kind", "")
    (contract,) = [c for c in rd.CONTRACTS.values() if c.settings_type is settings_type and (not c.kind or c.kind == kind)]
    return contract


def test_the_registry_is_robot_components_own_and_holds_the_same_table():
    from robot_components import registry

    assert rc.component is registry.component
    assert registry.COMPONENT_CLASS == BEFORE
    for name in BEFORE.values():
        assert issubclass(getattr(rc, name), rc.PartComponent)


def test_every_robot_drivers_outside_has_an_ideal_part_here():
    assert set(IDEAL) == set(rd.CONTRACTS)


@pytest.mark.parametrize("key", sorted(IDEAL))
def test_each_ideal_part_goes_in_the_component_it_went_in_before(key):
    driver = IDEAL[key]()
    contract = oracle(driver)
    assert contract.key == key
    box = rc.component(driver)
    if key in BEFORE:
        assert type(box) is getattr(rc, BEFORE[key])
        assert box.driver is driver
    else:
        from robot_components.hardware import ContractPart, part_class

        assert isinstance(box, ContractPart)
        assert type(box) is part_class(contract)
        assert box.part is driver


def test_an_explicit_contract_wins_over_detection():
    assert type(rc.component(rd.IdealSwitch("lamps"), rd.SWITCH_LIGHT)) is rc.SwitchComponent
    assert type(rc.component(IdealCanBus("can0"), contract=rd.CAN_BUS)) is rc.CanBusComponent
    from robot_components.hardware import part_class

    assert type(rc.component(rd.IdealGripper("claw"), rd.GRIPPER)) is part_class(rd.GRIPPER)


def test_options_reach_the_component():
    from robot_components.hardware import ContractPart

    gripper = rc.component(rd.IdealGripper("claw"), rd.GRIPPER, robot="arm", hz=7.0)
    assert isinstance(gripper, ContractPart)
    assert gripper.config.robot == "arm"
    assert gripper.config.hz == 7.0


def test_a_driver_no_outside_describes_is_refused_naming_contract():
    thermal = rd.IdealCamera("ir", "rgb")
    thermal.kind = "thermal"  # no camera outside has this kind
    with pytest.raises(TypeError, match="contract="):
        rc.component(thermal)

    class Mystery:
        name = "x"

        def settings(self):
            return object()

    with pytest.raises(TypeError, match="contract="):
        rc.component(Mystery())


def test_a_camera_kind_with_robot_msgs_settings_needs_no_robot_drivers_contract():
    """The typed rows are robot_msgs settings types (+ kind): a plain-Python camera that never imports robot_drivers
    still lands in its class."""
    camera = rd.IdealCamera("front", "rgbd")
    assert type(camera.settings()) is CameraSettings
    assert type(rc.component(camera)) is rc.RgbdCameraComponent
