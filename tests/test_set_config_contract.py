"""Acceptance: the set_config contract every RobotComponent answers (2026-12-11). Frozen before the build; the implementer
does not edit it.

Zach, 2026-12-11: "all configuration settings ... you should basically be able to set at any time"; "it shouldn't affect
the other components at all ... very decentralized"; "give the option that we can set one or many configurations ...
whether it's like atomic ... of course we want feedback"; "the component should probably say which ... configurations
... can be tuned live versus require the component to stop ... show that as ... metadata".

- **One or many**: a config message's None fields mean "leave as is"; set every field at startup, one or a few later.
- **Atomic by default**: every field applies or none does; on a refusal the previous config stays. `header.meta`
  `{"atomic": "false"}` applies field by field (best effort); `{"dry_run": "true"}` validates without applying.
- **Feedback**: after each set_config, `current_config` publishes what is in effect (read back), and `response` carries
  per-field outcomes in request order (applied / restarted / unchanged / refused + reason) and a generation number that
  counts applied changes (both in `header.meta`). A refusal never raises.
- **Per-field tiers**: `live`, `restart` (the component restarts only its own driver / stream), or `fixed`; published
  with `current_config` (`header.meta["apply"]`) and answered on `request` get_config. A part takes them from its driver
  when the driver declares them (its config's `header.meta["apply"]`), else a default.
- **RGBD**: a stream switched off (`depth_enabled=False`) is a declared port that sends nothing, and the diagnostics treat
  it as off on purpose, never stale or missing.
- **Names**: Settings is Config (robot_msgs 0.37): the camera's ports carry "sensor/CameraConfig", `register` takes
  `config_type=` (`settings_type=` still works).
"""

from __future__ import annotations

import dataclasses
import json
import time

import numpy as np
import pytest
from robot_msgs.interaction import CommandRequest
from robot_msgs.sensor import CameraConfig, Image, RgbdFrame
from robot_msgs.std import Header

import robot_components as rc

TIERS = {"exposure_time": "live", "gain": "live", "white_balance": "live", "auto_exposure": "live",
         "frame_rate": "restart", "color_enabled": "fixed", "depth_enabled": "restart"}


class FakeRgbd:
    """A CameraDriver (kind rgbd) that keeps its config in memory, refuses a gain above 30 dB (naming `gain`), declares
    its tiers in its config's header.meta["apply"], and sends no depth while depth is off. `configure` is atomic, as the
    robot_models PartBase promises: it checks every field before it changes any."""

    name, kind = "front", "rgbd"

    def __init__(self, *, declare_tiers: bool = True, depth_enabled: bool = True) -> None:
        self.config = CameraConfig(exposure_time=0.01, gain=6.0, white_balance=4600.0, auto_exposure=False,
                                   frame_rate=30.0, color_enabled=True, depth_enabled=depth_enabled)
        self.declare_tiers, self.configures, self.restarts = declare_tiers, 0, 0

    def read(self):
        header = Header(stamp=time.time(), frame_id="front_optical")
        color = Image(data=np.random.randint(0, 255, (4, 4, 3), np.uint8), encoding="rgb8", header=header)
        if not self.config.depth_enabled:
            return color  # the depth stream is off: no depth image at all
        depth = Image(data=np.full((4, 4), 0.5, np.float32), encoding="32FC1", header=header)
        return RgbdFrame(color=color, depth=depth, header=header)

    def camera_info(self):
        return None

    def status(self) -> str:
        return "operational"

    def settings(self) -> CameraConfig:
        meta = {"apply": json.dumps(TIERS)} if self.declare_tiers else {}
        return dataclasses.replace(self.config, header=Header(stamp=time.time(), frame_id="front", meta=meta))

    def configure(self, changes: CameraConfig) -> CameraConfig:
        self.configures += 1
        wanted = {f.name: getattr(changes, f.name) for f in dataclasses.fields(changes)
                  if f.name != "header" and getattr(changes, f.name) is not None}
        if wanted.get("gain", 0.0) > 30.0:
            raise ValueError(f"front: gain={wanted['gain']:g} dB is above the sensor's 30 dB")
        unsupported = [name for name in wanted if getattr(self.config, name) is None]
        if unsupported:
            raise ValueError(f"front does not support {unsupported}")
        if "depth_enabled" in wanted and wanted["depth_enabled"] != self.config.depth_enabled:
            self.restarts += 1
        self.config = dataclasses.replace(self.config, **wanted)
        return self.settings()

    def utilities(self):
        return ()

    def run(self, name, dry_run=False):
        raise KeyError(name)


def camera(**driver_options):
    driver = FakeRgbd(**driver_options)
    return rc.RgbdCameraComponent(driver=driver, config=rc.RgbdCameraComponent.Config(dx_period_s=0.0)), driver


def outcomes(response) -> list[list[str]]:
    return json.loads(response.header.meta["outcomes"])


def generation(message) -> int:
    return int(message.header.meta["generation"])


def started(component):
    out = component.update()
    assert out.current_config is not None  # the first step publishes the config as it reads back
    return out


# ── names ────────────────────────────────────────────────────────────────────────────────────────────────────────────


def test_the_camera_ports_carry_camera_config():
    ports = rc.RgbdCameraComponent._lk_ports
    for name in ("set_config", "current_config"):
        assert "CameraConfig" in str(ports[name].type), (name, ports[name].type)


def test_register_takes_config_type_and_still_takes_settings_type():
    from robot_components.registry import REGISTERED_TYPED

    @dataclasses.dataclass(frozen=True)
    class WidgetConfig:
        speed: float | None = None

    @dataclasses.dataclass(frozen=True)
    class GadgetConfig:
        speed: float | None = None

    rc.register("test/widget", rc.CameraComponent, config_type=WidgetConfig)
    rc.register("test/gadget", rc.CameraComponent, settings_type=GadgetConfig)
    assert REGISTERED_TYPED[(WidgetConfig, "")] == "test/widget"
    assert REGISTERED_TYPED[(GadgetConfig, "")] == "test/gadget"


# ── one or many, feedback ────────────────────────────────────────────────────────────────────────────────────────────


def test_one_field_changes_only_that_field_and_answers_per_field():
    component, driver = camera()
    started(component)
    out = component.update(set_config=CameraConfig(exposure_time=0.02))
    assert out.current_config.exposure_time == pytest.approx(0.02)
    assert out.current_config.gain == 6.0 and out.current_config.white_balance == 4600.0  # left as is
    assert out.response is not None and out.response.status == "done"
    assert outcomes(out.response) == [["exposure_time", "applied", ""]]
    assert generation(out.response) == generation(out.current_config) == 1


def test_many_fields_answer_in_request_order_and_the_generation_counts_applied_changes():
    component, _ = camera()
    started(component)
    out = component.update(set_config=CameraConfig(white_balance=5000.0, exposure_time=0.02))
    # request order is the message's field order (exposure_time is declared before white_balance)
    assert [row[0] for row in outcomes(out.response)] == ["exposure_time", "white_balance"]
    assert {row[1] for row in outcomes(out.response)} == {"applied"}
    assert generation(out.current_config) == 1
    out = component.update(set_config=CameraConfig(gain=7.0))
    assert generation(out.current_config) == 2


def test_a_value_already_in_effect_is_unchanged_and_the_driver_is_not_called():
    component, driver = camera()
    started(component)
    before = driver.configures
    out = component.update(set_config=CameraConfig(gain=6.0))
    assert outcomes(out.response) == [["gain", "unchanged", ""]]
    assert driver.configures == before
    assert generation(out.response) == 0


def test_the_response_echoes_a_request_id_given_in_the_meta():
    component, _ = camera()
    started(component)
    out = component.update(set_config=CameraConfig(gain=7.0, header=Header(meta={"request_id": "tuner-42"})))
    assert out.response.request_id == "tuner-42"


# ── atomic, best effort, dry run ─────────────────────────────────────────────────────────────────────────────────────


def test_atomic_by_default_one_bad_field_changes_nothing_and_the_response_names_it():
    component, driver = camera()
    started(component)
    out = component.update(set_config=CameraConfig(exposure_time=0.02, gain=40.0))  # gain is out of range
    assert driver.config.exposure_time == 0.01 and driver.config.gain == 6.0  # nothing changed
    assert out.current_config.exposure_time == pytest.approx(0.01)  # what is in effect, read back
    assert out.response.status == "refused"
    rows = {row[0]: row for row in outcomes(out.response)}
    assert rows["gain"][1] == "refused" and "30 dB" in rows["gain"][2]
    assert rows["exposure_time"][1] == "refused" and "gain" in rows["exposure_time"][2]  # not applied because of gain
    assert generation(out.response) == 0
    assert "gain" in out.response.text


def test_per_field_applies_the_good_fields_and_refuses_the_bad_one():
    component, driver = camera()
    started(component)
    message = CameraConfig(exposure_time=0.02, gain=40.0, header=Header(meta={"atomic": "false"}))
    out = component.update(set_config=message)
    assert driver.config.exposure_time == 0.02 and driver.config.gain == 6.0
    rows = {row[0]: row[1] for row in outcomes(out.response)}
    assert rows == {"exposure_time": "applied", "gain": "refused"}
    assert generation(out.current_config) == 1


def test_a_dry_run_validates_without_applying():
    component, driver = camera()
    started(component)
    before = driver.configures
    message = CameraConfig(exposure_time=0.02, color_enabled=False, header=Header(meta={"dry_run": "true"}))
    out = component.update(set_config=message)
    assert driver.configures == before and driver.config.exposure_time == 0.01
    rows = {row[0]: row[1] for row in outcomes(out.response)}
    assert rows["exposure_time"] == "applied"  # what would happen; dry_run says it did not (like_keras ConfigUpdate)
    assert rows["color_enabled"] == "refused"  # a fixed field
    assert out.response.header.meta["dry_run"] == "true"
    assert generation(out.response) == 0


def test_an_unsupported_field_is_refused_by_name():
    component, _ = camera()
    started(component)
    out = component.update(set_config=CameraConfig(focus=1.0))
    rows = outcomes(out.response)
    assert rows[0][0] == "focus" and rows[0][1] == "refused"


def test_a_refusal_never_raises_and_the_component_keeps_serving():
    component, _ = camera()
    started(component)
    component.update(set_config=CameraConfig(gain=99.0))
    out = component.update()
    assert out.current_state is not None


def test_disabled_control_refuses_a_set_config_with_a_response():
    component, driver = camera()
    started(component)
    out = component.update(control=False, set_config=CameraConfig(gain=7.0))
    assert driver.config.gain == 6.0
    assert out.response.status == "refused" and "disabled" in out.response.text


# ── tiers ────────────────────────────────────────────────────────────────────────────────────────────────────────────


def test_current_config_carries_the_drivers_tiers_and_get_config_answers_them():
    component, _ = camera()
    out = started(component)
    assert json.loads(out.current_config.header.meta["apply"]) == TIERS
    out = component.update(request=CommandRequest(header=Header(stamp=0.0), request_id="r1", source="test", text="get_config",
                                                         verb="get_config"))
    assert json.loads(out.response.header.meta["apply"]) == TIERS


def test_a_restart_field_answers_restarted_and_a_fixed_field_is_refused_without_calling_the_driver():
    component, driver = camera()
    started(component)
    out = component.update(set_config=CameraConfig(depth_enabled=False))
    assert outcomes(out.response) == [["depth_enabled", "restarted", ""]]
    assert driver.restarts == 1
    before = driver.configures
    out = component.update(set_config=CameraConfig(color_enabled=False))
    assert outcomes(out.response)[0][:2] == ["color_enabled", "refused"]
    assert "fixed" in outcomes(out.response)[0][2]
    assert driver.configures == before


def test_a_driver_without_tiers_gets_a_default_for_every_field_it_supports():
    component, _ = camera(declare_tiers=False)
    out = started(component)
    tiers = json.loads(out.current_config.header.meta["apply"])
    supported = [f.name for f in dataclasses.fields(CameraConfig) if f.name != "header"
                 and getattr(out.current_config, f.name) is not None]
    assert set(tiers) == set(supported)
    assert set(tiers.values()) <= {"live", "restart", "fixed"}


def test_a_software_component_answers_set_config_with_a_refusal():
    import like_keras as lk

    class Planner(rc.RobotComponent):
        goal = lk.In(float, optional=True)
        current_state = lk.Out(float)

        def step(self, inputs, publish, *, changed):
            return {"current_state": 1.0}, None, None

    planner = Planner()
    planner.update()

    @dataclasses.dataclass(frozen=True)
    class Change:
        dx_period_s: float | None = None

    out = planner.update(set_config=Change(dx_period_s=2.0))
    assert out.response is not None and out.response.status == "refused"


# ── RGBD: a stream switched off ──────────────────────────────────────────────────────────────────────────────────────


def test_depth_off_sends_nothing_on_depth_while_colour_continues_and_back_on_resumes():
    component, _ = camera()
    out = started(component)
    assert out.depth is not None and out.current_state is not None
    out = component.update(set_config=CameraConfig(depth_enabled=False))
    assert out.current_config.depth_enabled is False
    for _ in range(5):
        out = component.update()
        assert out.depth is None and out.current_state is not None
    out = component.update(set_config=CameraConfig(depth_enabled=True))
    out = component.update()
    assert out.depth is not None


def test_depth_off_on_purpose_is_never_diagnosed_as_missing_or_stale():
    from robot_components.diagnostics import RgbdCameraDiagnostics

    spec = RgbdCameraDiagnostics()
    short = dataclasses.replace(spec, depth_valid=dataclasses.replace(spec.depth_valid, window_s=0.5))
    driver = FakeRgbd()
    component = rc.RgbdCameraComponent(driver=driver,
                                       config=rc.RgbdCameraComponent.Config(dx_period_s=0.0, dx=short))
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:  # depth seen: its task has evidence
        out = component.update()
        time.sleep(0.02)
    assert "depth_valid" not in out.diagnostics.message.split("pass")[-1], out.diagnostics.message
    component.update(set_config=CameraConfig(depth_enabled=False))
    deadline = time.monotonic() + 1.5  # three times the depth window: a missing-depth check would have fired by now
    while time.monotonic() < deadline:
        out = component.update()
        time.sleep(0.02)
    # WHY not `level == "ok"`: a loaded machine can miss the colour stamp's 0.1 s warn limit in an eager loop; what this
    # holds is that no depth or stamp check is among the culprits or the checks not judged (NoSamples, NotApplicable)
    culprits = out.diagnostics.message.split("pass")[-1]
    for check in ("depth", "stamp", "frame_rate"):  # the colour checks still read the colour image's stamp
        assert check not in culprits, out.diagnostics.message
    assert out.diagnostics.code not in ("NoSamples", "NoDepth", "FrameStale"), out.diagnostics.code
