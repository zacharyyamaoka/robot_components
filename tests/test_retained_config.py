"""Acceptance: every config / description output is a retained Out (like_keras `Out(T, retain=1)`, CONTRACT §15 A99).

A component sends `current_config` (and a camera its `camera_info`, a hardware part its `settings`) on the first step
and after a change only. A reader that subscribes later (`lk echo --once canN__current_config`, RobotDx, a Foxglove
layout opened after start) got nothing, ever. Retained, it is given the last value the moment it subscribes, in
process, on the attach socket, on dora and on the recorder's Foxglove WebSocket (like_keras tests/test_retain.py
proves each path, with a non-retained control). Streaming state (`current_state`, images, `depth`, `compressed`, a
part's `read`) is never retained: a late reader waits one step for the next value, and a stale frame is worse than
none.

Frozen before the implementation (2026-12-12, end-to-end lane L7); twins only, no device is opened.

    env -u VIRTUAL_ENV /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- \
        uv run --directory /home/bam/robot_components pytest -q tests/test_retained_config.py
"""

from __future__ import annotations

import os
import time

import pytest

os.environ.setdefault("BAM_LANE_NO_DEVICES", "1")

import like_keras as lk  # noqa: E402
from robot_msgs.control import CanBusConfig  # noqa: E402

import robot_components as rc  # noqa: E402
from robot_drivers.can_bus import IdealCanBus  # noqa: E402

RETAINED = ("current_config", "camera_info", "settings")  # sent on change only: config and description
STREAMING = ("current_state", "depth", "compressed", "read", "state")  # sent every step / every new frame


def _classes() -> list[type]:
    classes = [value for name in rc.__all__ if isinstance(value := getattr(rc, name), type)
               and issubclass(value, lk.Component)]
    classes.append(rc.servo_bus_class(("j1", "j2")))  # its views' flat ports: j1__current_config, ...
    hardware = pytest.importorskip("robot_components.hardware")
    classes.append(type("Settings", (hardware.ContractPart,), hardware._ports("sensor/Image", "", "sensor/CameraConfig")))
    return classes


def _kind(port_name: str) -> str:
    return port_name.rsplit("__", 1)[-1]  # a view's port j1__current_config is its kind's current_config


def test_config_and_description_outs_are_retained_and_streaming_state_is_not():
    seen = set()
    wrong = []
    for cls in _classes():
        for name, port in cls._lk_ports.items():
            if not isinstance(port, lk.Out):
                continue
            kind = _kind(name)
            if kind in RETAINED:
                seen.add(kind)
                if getattr(port, "retain", 0) != 1:
                    wrong.append(f"{cls.__name__}.{name} is not retained")
            elif kind in STREAMING and getattr(port, "retain", 0):
                wrong.append(f"{cls.__name__}.{name} is streaming state, retained")
    assert seen == set(RETAINED), seen  # the ruler saw every kind it rules on
    assert wrong == [], wrong


def test_a_late_in_process_subscriber_gets_the_current_config_with_no_new_publish(tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path))
    system = lk.System(f"retained_can_{os.getpid()}")
    bus = system.add(rc.CanBusComponent(driver=IdealCanBus("can0")), "can0")
    deployment = lk.Deployment(system)
    deployment.place(bus, hz=20)
    deployment.start()
    try:
        time.sleep(1.0)  # current_config went out on the first step, ~20 steps ago, and not since
        configs, states = [], []
        deployment._run.subscribe(bus, "current_config", lambda value, sent: configs.append(value))
        deployment._run.subscribe(bus, "current_state", lambda value, sent: states.append(value))
        time.sleep(0.2)
    finally:
        deployment.stop()
    assert states, "the bus kept stepping (the streaming port still flows)"
    assert len(configs) == 1 and isinstance(configs[0], CanBusConfig), configs  # the kept one, given at once
