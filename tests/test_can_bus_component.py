"""Acceptance: the CAN bus part type (robot_drivers' CAN_BUS, key `can_bus`) in its typed component, `CanBusComponent`.

Frozen before the implementation (2026-12-10); the implementer does not edit it.

- `CanBusComponent(PartComponent)` is read-only: a bus adapter is a sensor of the bus it serves (the servos own the
  frames), so it adds no port to RobotComponent's standard ones, `set_state` least of all. `current_state` is a
  robot_msgs CanBusStatus; `set_config` / `current_config` carry robot_msgs' CanBusSettings, typed (the contract has
  settings: bitrates, FD, termination).
- `CanBusDriver` is its Protocol; its diagnostics spec is robot_diagnostics' `CanBusDiagnostics` (bus state from ISO
  11898-1 fault confinement; the error counters as readings), re-exported, never a copy.
- A driver whose settings are not CanBusSettings is refused at activate.
- robot_drivers' D3 ruler (`robot_drivers.component.check_component`) puts a CAN bus in CanBusComponent and passes.

Twins only (BAM_LANE_NO_DEVICES=1). The fdcanusb's twin runs in driver_moteus' own D3 test
(tests/test_d3_can_bus_component.py there).

    env -u VIRTUAL_ENV /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- \
        uv run --directory /home/bam/robot_components pytest -q tests/test_can_bus_component.py
"""

from __future__ import annotations

import os

import pytest

os.environ.setdefault("BAM_LANE_NO_DEVICES", "1")

import robot_diagnostics  # noqa: E402
from robot_msgs.control import CanBusSettings, CanBusStatus  # noqa: E402

import robot_components as rc  # noqa: E402
from robot_components.driver_protocols import missing_calls  # noqa: E402
from robot_drivers import CAN_BUS, IdealSwitch  # noqa: E402
from robot_drivers.can_bus import IdealCanBus  # noqa: E402
from robot_drivers.component import check_component, component  # noqa: E402

FACILITY = ("log", "metrics")


# ---------------------------------------------------------------------------------------------------- the class


def test_can_bus_component_is_a_read_only_part_component_on_the_can_bus_messages():
    assert issubclass(rc.CanBusComponent, rc.PartComponent)
    ports = rc.CanBusComponent._lk_ports
    extra = {n for n in ports if n not in FACILITY} - set(rc.STANDARD_INPUTS) - set(rc.STANDARD_OUTPUTS)
    assert extra == set()
    assert "set_state" not in ports
    assert ports["current_state"].type == "control/CanBusStatus"
    assert ports["set_config"].type == "control/CanBusSettings"
    assert ports["current_config"].type == "control/CanBusSettings"


def test_can_bus_driver_protocol_and_robot_diagnostics_spec_are_exported():
    assert missing_calls(IdealCanBus("can0"), rc.CanBusDriver) == ()
    assert missing_calls(object(), rc.CanBusDriver)  # names what a non-bus lacks
    assert rc.CanBusDiagnostics is robot_diagnostics.CanBusDiagnostics
    assert isinstance(rc.CanBusComponent.Config().dx, rc.CanBusDiagnostics)


def test_a_driver_that_is_not_a_can_bus_is_refused_at_activate():
    with pytest.raises(TypeError, match="CanBus"):
        rc.CanBusComponent(driver=IdealSwitch("lamps", "light")).update()


# ---------------------------------------------------------------------------------------------------- the bus


def test_one_update_reads_the_bus_with_ok_diagnostics():
    out = rc.CanBusComponent(driver=IdealCanBus("can0")).update()
    assert isinstance(out.current_state, CanBusStatus) and out.current_state.state == "active"
    assert out.current_state.nominal_bitrate == 1e6 and out.current_state.data_bitrate == 5e6
    assert isinstance(out.current_config, CanBusSettings) and out.current_config.fd is True
    assert out.diagnostics is not None and out.diagnostics.level == "ok", out.diagnostics


def test_a_bus_off_reading_turns_the_diagnostics_to_error():
    bus = rc.CanBusComponent(driver=IdealCanBus("can0", tx_errors_per_read=300))  # TEC 300 from the second read on
    assert bus.update().diagnostics.level == "ok"
    out = bus.update()
    assert out.current_state.state == "bus_off"
    assert out.diagnostics.level == "error", out.diagnostics


def test_set_config_changes_the_bitrate_and_current_config_reads_it_back():
    bus = rc.CanBusComponent(driver=IdealCanBus("can0"))
    out = bus.update(set_config=CanBusSettings(nominal_bitrate=5e5))
    assert isinstance(out.current_config, CanBusSettings)
    assert out.current_config.nominal_bitrate == 5e5
    assert bus.state.refusal == ""


def test_a_refused_setting_is_held_not_raised_and_the_bus_keeps_its_old_one():
    bus = rc.CanBusComponent(driver=IdealCanBus("can0"))
    out = bus.update(set_config=CanBusSettings(nominal_bitrate=2e6))  # above CAN's 1 Mbit/s arbitration ceiling
    assert bus.state.refusal != ""
    assert out.current_state.nominal_bitrate == 1e6


# ---------------------------------------------------------------------------------------------------- the ruler


def test_the_robot_drivers_ruler_puts_it_in_can_bus_component_and_passes():
    assert type(component(IdealCanBus("can0"), CAN_BUS)) is rc.CanBusComponent
    assert type(component(IdealCanBus("can0"))) is rc.CanBusComponent  # contract_of finds CAN_BUS on its own
    check_component(IdealCanBus("can0"), CAN_BUS)
