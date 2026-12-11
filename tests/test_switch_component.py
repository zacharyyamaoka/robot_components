"""Acceptance: the switch part type (robot_drivers' SWITCH_LIGHT) in its typed component, `SwitchComponent`.

Frozen before the implementation (2026-12-10); the implementer does not edit it.

- `SwitchComponent(PartComponent)` is an actuator: it adds `set_state` (a robot_msgs SwitchCommand) to RobotComponent's
  ports, as ServoComponent and ConveyorComponent do; `current_state` is a SwitchState; `set_config` / `current_config`
  carry robot_msgs' SwitchSettings, typed (robot_msgs has them since 0.35).
- `SwitchDriver` is its Protocol; `SwitchDiagnostics` its diagnostics spec.
- `set_state` is latest: the last command is re-sent every step, which under a board watchdog is the keep-alive
  (robot_drivers PEP 0003, decision 4).
- robot_drivers' D3 ruler (`robot_drivers.component.check_component`) puts a switch in SwitchComponent and passes,
  on robot_drivers' IdealSwitch and on driver_iot_relay's LightPart (its firmware twin).

Twins only (BAM_LANE_NO_DEVICES=1). driver_iot_relay's source goes on sys.path; a missing checkout skips its rows.

    env -u VIRTUAL_ENV /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- \
        uv run --directory /home/bam/robot_components pytest -q tests/test_switch_component.py
"""

from __future__ import annotations

import importlib.util
import os
import pathlib
import sys

import pytest

os.environ.setdefault("BAM_LANE_NO_DEVICES", "1")
source = pathlib.Path(os.environ.get("DRIVER_IOT_RELAY_SRC", pathlib.Path.home() / "driver_iot_relay")) / "src"
if source.is_dir() and str(source) not in sys.path:
    sys.path.insert(0, str(source))

from robot_msgs.control import SwitchCommand, SwitchSettings, SwitchState  # noqa: E402

import robot_components as rc  # noqa: E402
from robot_components.driver_protocols import missing_calls  # noqa: E402
from robot_drivers import SWITCH_LIGHT, IdealSwitch  # noqa: E402
from robot_drivers.component import check_component, component  # noqa: E402

FACILITY = ("log", "metrics")


def needs(*packages: str):
    missing = [p for p in packages if importlib.util.find_spec(p) is None]
    return pytest.mark.skipif(bool(missing), reason=f"{missing} not on this machine")


def light_twin():
    from driver_iot_relay.part import LightPart

    return LightPart("lamps")  # relay="firmware_twin", the default


def close(driver) -> None:
    closer = getattr(driver, "close", None)
    if callable(closer):
        closer()


SWITCHES = [
    pytest.param(lambda: IdealSwitch("lamps", "light"), id="ideal_switch"),
    pytest.param(light_twin, id="light_twin", marks=needs("driver_iot_relay")),
]


def on(value: bool) -> SwitchCommand:
    return SwitchCommand(name=("lamps",), on=value)


class Counting:
    """IdealSwitch with its commands counted (every call of the SwitchDriver protocol passes through)."""

    def __init__(self) -> None:
        self.inner, self.commands = IdealSwitch("lamps", "light"), 0
        self.name, self.kind = self.inner.name, self.inner.kind

    def command(self, command):
        self.commands += 1
        return self.inner.command(command)

    def __getattr__(self, name):
        return getattr(self.inner, name)


# ---------------------------------------------------------------------------------------------------- the class


def test_switch_component_is_an_actuator_part_component_on_the_switch_messages():
    assert issubclass(rc.SwitchComponent, rc.PartComponent)
    ports = rc.SwitchComponent._lk_ports
    extra = {n for n in ports if n not in FACILITY} - set(rc.STANDARD_INPUTS) - set(rc.STANDARD_OUTPUTS)
    assert extra == {"set_state"}
    assert ports["set_state"].type == "control/SwitchCommand"
    assert ports["current_state"].type == "control/SwitchState"
    assert ports["set_config"].type == "control/SwitchSettings"
    assert ports["current_config"].type == "control/SwitchSettings"


def test_switch_driver_protocol_and_diagnostics_are_exported():
    assert missing_calls(IdealSwitch("lamps", "light"), rc.SwitchDriver) == ()
    assert missing_calls(object(), rc.SwitchDriver)  # names what a non-switch lacks
    assert isinstance(rc.SwitchComponent.Config().dx, rc.SwitchDiagnostics)


def test_a_driver_that_is_not_a_switch_is_refused_at_activate():
    from robot_drivers import IdealConveyor

    with pytest.raises(TypeError, match="SwitchDriver"):
        rc.SwitchComponent(driver=IdealConveyor("belt")).update()


# ---------------------------------------------------------------------------------------------------- each switch


@pytest.mark.parametrize("make", SWITCHES)
def test_one_update_reads_the_switch_with_ok_diagnostics(make):
    driver = make()
    try:
        out = rc.SwitchComponent(driver=driver).update()
        assert isinstance(out.current_state, SwitchState) and out.current_state.name == ("lamps",)
        assert out.current_state.on is False
        assert isinstance(out.current_config, SwitchSettings)
        assert out.diagnostics is not None and out.diagnostics.level == "ok", out.diagnostics
    finally:
        close(driver)


@pytest.mark.parametrize("make", SWITCHES)
def test_set_state_switches_it_on_and_off(make):
    driver = make()
    try:
        lamps = rc.SwitchComponent(driver=driver)
        assert lamps.update(set_state=on(True)).current_state.on is True
        out = lamps.update(set_state=on(False))
        assert out.current_state.on is False
        assert lamps.state.refusal == ""
        assert out.diagnostics.level == "ok", out.diagnostics
    finally:
        close(driver)


@pytest.mark.parametrize("make", SWITCHES)
def test_set_config_sets_the_watchdog_and_current_config_reads_it_back(make):
    driver = make()
    try:
        lamps = rc.SwitchComponent(driver=driver)
        out = lamps.update(set_config=SwitchSettings(watchdog_timeout=10.0))
        assert isinstance(out.current_config, SwitchSettings)
        assert out.current_config.watchdog_timeout == 10.0
    finally:
        close(driver)


def test_the_last_command_is_re_sent_each_step_as_the_watchdogs_keep_alive():
    driver = Counting()
    lamps = rc.SwitchComponent(driver=driver)
    lamps.update(set_state=on(True))
    before = driver.commands
    lamps.update()
    lamps.update()
    assert driver.commands - before == 2


@pytest.mark.parametrize("make", SWITCHES)
def test_the_robot_drivers_ruler_puts_it_in_switch_component_and_passes(make):
    driver = make()
    try:
        assert type(component(driver, SWITCH_LIGHT)) is rc.SwitchComponent
        assert type(component(driver)) is rc.SwitchComponent  # contract_of finds SWITCH_LIGHT on its own
    finally:
        close(driver)
    driver = make()
    try:
        check_component(driver, SWITCH_LIGHT)
    finally:
        close(driver)
