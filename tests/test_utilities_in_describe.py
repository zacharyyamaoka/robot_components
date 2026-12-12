"""A like_keras DESCRIBE carries every part's live utility list (RobotDx device-pages contract v1, lane C, 2026-12-11).

Zach, 2026-12-11 ("Ok I completley agree, please dispatch sub agents to build this all out"): RobotDx shows a device's
utilities from its contract before any owner runs, and from the driver's own live list once one does. The live list
reaches RobotDx through the owner's DESCRIBE sheet: `components[leaf].params.utilities`, as
`[[name, title, summary, side_effect], ...]`, the key and shape `robot_components.hardware`'s generated wrapper
(`part_component`, PartParams.utilities) already publishes. These tests hold every typed component (ServoComponent,
CameraComponent, ... on RobotComponent / PartComponent) to the same key and shape, and pin that a utility run over
`request` with args=(1.0,) is a dry run.

Twins only: no device is opened.

    env -u VIRTUAL_ENV /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- \
        uv run --directory /home/bam/robot_components pytest -q tests/test_utilities_in_describe.py
"""

from __future__ import annotations

import os
import uuid

import pytest

os.environ.setdefault("BAM_LANE_NO_DEVICES", "1")

import like_keras as lk
from robot_msgs.interaction import CommandRequest
from robot_msgs.std import Header

import robot_components as pt
import robot_components.hardware as lkp
from robot_models.interfaces.camera_model import camera_model_part
from robot_models.interfaces.generic import GenericCamera, GenericServo
from robot_models.interfaces.joint_model import joint_model_part
from robot_models.joint_model import RigidJointModel
from robot_models.sensors.camera_model import IdealScene, PinholeCameraModel


def unique(prefix: str) -> str:
    return f"{prefix}_{uuid.uuid4().hex[:8]}"


def generic_servo(name: str = "hinge") -> GenericServo:
    return GenericServo(name, model=joint_model_part(RigidJointModel(), name=name))


def generic_camera(kind: str = "rgbd", name: str = "front_camera") -> GenericCamera:
    return GenericCamera(name, model=camera_model_part(PinholeCameraModel.ideal(), IdealScene(), name=name), kind=kind)


TYPED = [
    pytest.param(pt.ServoComponent, generic_servo, id="servo"),
    pytest.param(pt.CameraComponent, lambda: generic_camera("rgb"), id="camera_rgb"),
    pytest.param(pt.RgbdCameraComponent, lambda: generic_camera("rgbd"), id="camera_rgbd"),
]


def as_rows(part) -> list[list[str]]:
    """The DESCRIBE shape of a part's utilities (JSON: lists, not tuples)."""
    return [[u.name, u.title, u.summary, u.side_effect] for u in part.utilities()]


def described_utilities(leaf_class, part) -> list:
    """`describe()["components"][leaf]["params"]["utilities"]` of one leaf on an in-process Deployment."""
    with lk.System(unique("cell")) as cell:
        leaf = leaf_class(driver=part) if leaf_class is not None else lkp.part_component(part)
        leaf()
    deployment = lk.Deployment(cell)
    deployment.place(leaf, hz=10)
    sheet = deployment.describe()
    (params,) = [value["params"] for value in sheet["components"].values()]
    return params["utilities"]


@pytest.mark.parametrize("leaf_class, make", TYPED)
def test_typed_component_sheet_has_part_utilities(leaf_class, make):
    part = make()
    assert part.utilities(), "the twin should offer utilities, or this test proves nothing"
    assert described_utilities(leaf_class, part) == as_rows(part)


@pytest.mark.parametrize("leaf_class, make", TYPED)
def test_wrapper_and_typed_shapes_equal(leaf_class, make):
    """The generated wrapper (hardware.part_component) and the typed component describe one part identically."""
    assert described_utilities(leaf_class, make()) == described_utilities(None, make())


def test_software_component_describes_no_utilities():
    """A RobotComponent without a driver still carries the key (empty), so a reader never needs a fallback."""

    class Planner(pt.RobotComponent):
        def step(self, inputs, publish, *, changed):
            return {"current_state": 0}, None, None

    with lk.System(unique("cell")) as cell:
        planner = Planner()
        planner()
    deployment = lk.Deployment(cell)
    deployment.place(planner, hz=10)
    (params,) = [value["params"] for value in deployment.describe()["components"].values()]
    assert params["utilities"] == []


def test_run_utility_dry_run_over_request():
    servo = pt.ServoComponent(driver=generic_servo())
    request = CommandRequest(header=Header(stamp=0.0), request_id="dry-1", source="test", text="reboot", verb="reboot",
                             args=(1.0,))
    response = servo.update(request=request).response
    assert response.status == "done", response.text
    assert response.request_id == "dry-1"
    assert response.header.meta["dry_run"] == "true" and response.header.meta["utility"] == "reboot"
    assert lkp.utility_result(response).dry_run is True
