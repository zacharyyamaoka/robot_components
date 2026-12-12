"""Acceptance: every component in the registry passes like_keras's config conformance kit, on its sim driver
(like_keras CONTRACT §15 A97), and the set_config port judges a change with like_keras's own judge.

Written before the build (2026-12-12). Zach, 2026-12-12: "the mechanisms itself we can kinda like get working in like
keras and then in robot components, each component should be tested to make sure like their config stuff works".

- **The kit, per component**: `like_keras.testing.ConfigConformance` runs each registry component (every robot_drivers
  outside's generic sim driver through `robot_components.component`, plus the servo bus on driver_moteus's firmware
  twin when that is installed) beside a neighbour and checks its Config's eight promises. Every Config field must
  declare its tier; the samples come from `sample_for`, which changes a value without breaking it (a threshold, a
  string, a utility row).
- **One judge**: the set_config port's field-by-field verdict is `like_keras.config.check_fields` and its atomic rule
  `like_keras.config.all_or_none` (no copy of either here), and a set_config leaves a `like_keras.config.ConfigUpdate`
  behind (`last_config_update`) that says the same as its `response`.

    cd ~/robot_components && env -u VIRTUAL_ENV uv run pytest -q tests/test_config_conformance.py
"""

from __future__ import annotations

import dataclasses
import importlib.util
import json
import os
import pathlib
import sys
import uuid

import pytest

os.environ.setdefault("BAM_LANE_NO_DEVICES", "1")
SOURCE = pathlib.Path(os.environ.get("DRIVER_MOTEUS_SRC", pathlib.Path.home() / "driver_moteus")) / "src"
if SOURCE.is_dir() and str(SOURCE) not in sys.path:  # as tests/test_servo_bus.py finds the twin
    sys.path.insert(0, str(SOURCE))

import robot_drivers as rd
from like_keras.config import ConfigUpdate
from like_keras.testing import ConfigConformance
from robot_msgs.sensor import CameraConfig

import robot_components as rc

SIM = {
    "servo": lambda: rd.GenericServoDriver("hinge"),
    "camera/rgb": lambda: rd.GenericCameraDriver("front", "rgb"),
    "camera/rgbd": lambda: rd.GenericCameraDriver("front", "rgbd"),
    "camera/hyperspectral": lambda: rd.GenericCameraDriver("hsi", "hyperspectral"),
    "gripper": lambda: rd.GenericGripperDriver("claw"),
    "conveyor": lambda: rd.GenericConveyorDriver("belt"),
    "encoder": lambda: rd.GenericEncoderDriver("j1_encoder"),
    "compute": lambda: rd.GenericComputeDriver("pc"),
    "cpu": lambda: rd.GenericCpuDriver(),
    "memory": lambda: rd.GenericMemoryDriver(),
    "gpu": lambda: rd.GenericGpuDriver(),
    "fan": lambda: rd.GenericFanDriver(),
    "disk": lambda: rd.GenericDiskDriver(),
    "network_interface": lambda: rd.GenericNetworkInterfaceDriver(),
    "can_bus": lambda: rd.GenericCanBusDriver("can0"),
    "switch/light": lambda: rd.GenericSwitchDriver("lamps"),
}
"""Every outside robot_drivers declares, by contract key, built on its generic (sim) driver."""

HAVE_TWIN = all(importlib.util.find_spec(name) is not None for name in ("driver_moteus", "moteus"))


def servo_bus():
    """A ServoBusComponent over two firmware-twin moteus boards on one twin bus (driver_moteus's sim, no hardware)."""
    from driver_moteus import MoteusConfig, MoteusServoTwin, VirtualClock
    from driver_moteus.bus_part import MoteusBusPart
    from driver_moteus.twin_bus import SharedTwinBus
    from driver_moteus.twin_wire import FirmwareTwinWire

    channels = {"j1": 11, "j2": 12}
    clock = VirtualClock()
    wires = [FirmwareTwinWire(MoteusServoTwin(MoteusConfig(), can_id, clock=clock), period_s=0.0,
                              board_uuid=uuid.UUID(int=can_id)) for can_id in channels.values()]
    bus = SharedTwinBus(wires, clock, period_s=0.01)
    part = MoteusBusPart("arm_bus", channels, transport=bus, period_s=0.01, clock=clock.monotonic, read_only=False,
                         max_effort_nm=0.5, max_velocity_rad_s=0.5)
    return rc.ServoBusComponent(driver=part)


def sample_for(value):
    """A value of the same kind as `value` that differs from it and keeps the component working: a number grows, a
    string gains a suffix, a utilities table gains a row, a dataclass (a diagnostics spec) changes its first float
    threshold, recursively."""
    if isinstance(value, bool):
        return not value
    if isinstance(value, float):
        return value * 1.5 + 0.25
    if isinstance(value, int):
        return value + 1
    if isinstance(value, str):
        return f"{value}_conformance"
    if isinstance(value, tuple):
        return (*value, ("conformance", "Conformance", "added by the kit's sample", "none"))
    if dataclasses.is_dataclass(value):
        for field in dataclasses.fields(value):
            inner = getattr(value, field.name)
            if isinstance(inner, float) and not isinstance(inner, bool):
                return dataclasses.replace(value, **{field.name: sample_for(inner)})
        for field in dataclasses.fields(value):
            inner = getattr(value, field.name)
            if dataclasses.is_dataclass(inner) and not isinstance(inner, type):
                changed = sample_for(inner)
                if changed != inner:
                    return dataclasses.replace(value, **{field.name: changed})
        return value
    raise TypeError(f"no sample for {value!r}")


def samples(component) -> dict:
    return {field.name: sample_for(getattr(component.config, field.name))
            for field in dataclasses.fields(component.config)}


def kit_for(factory) -> ConfigConformance:
    return ConfigConformance(factory, samples(factory()))


CASES = {key: (lambda make=make: rc.component(make())) for key, make in SIM.items()}
CASES["servo_bus"] = servo_bus


@pytest.mark.parametrize("key", sorted(CASES))
def test_every_registry_component_passes_the_config_conformance_kit(key):
    if key == "servo_bus" and not HAVE_TWIN:
        pytest.skip("driver_moteus's firmware twin is not installed here")
    kit_for(CASES[key]).check()


def test_every_outside_has_a_case():
    assert set(SIM) == set(rd.CONTRACTS)


# ---------------------------------------------------------------- one judge: like_keras's


def test_the_set_config_port_judges_with_like_keras(monkeypatch):
    from like_keras import config as lk_config

    calls = {"check_fields": 0, "all_or_none": 0}
    for name in calls:
        real = getattr(lk_config, name)

        def spy(*args, _real=real, _name=name, **kwargs):
            calls[_name] += 1
            return _real(*args, **kwargs)

        monkeypatch.setattr(lk_config, name, spy)
    camera = rc.component(rd.GenericCameraDriver("front", "rgbd"), config=rc.RgbdCameraComponent.Config(dx_period_s=0.0))
    camera.update()
    camera.update(set_config=CameraConfig(exposure_time=0.002, focus=1.0))  # focus: unsupported, so atomic refuses all
    assert calls["check_fields"] >= 1 and calls["all_or_none"] >= 1


def test_a_set_config_leaves_a_like_keras_config_update_that_matches_its_response():
    camera = rc.component(rd.GenericCameraDriver("front", "rgbd"), config=rc.RgbdCameraComponent.Config(dx_period_s=0.0))
    camera.update()
    out = camera.update(set_config=CameraConfig(exposure_time=0.002))
    update = camera.last_config_update
    assert isinstance(update, ConfigUpdate)
    assert [[row.field, row.outcome, row.reason] for row in update.rows] == json.loads(out.response.header.meta["outcomes"])
    assert update.generation == int(out.response.header.meta["generation"]) == 1
    assert update.ok and update.landed and not update.dry_run
    assert update.config.exposure_time == pytest.approx(0.002)
    dry = camera.update(set_config=CameraConfig(exposure_time=0.003, header=_meta(dry_run="true")))
    assert camera.last_config_update.dry_run and not camera.last_config_update.landed
    assert camera.last_config_update.generation == 1 and dry.response.header.meta["dry_run"] == "true"


def _meta(**meta):
    from robot_msgs.std import Header

    return Header(meta=meta)
