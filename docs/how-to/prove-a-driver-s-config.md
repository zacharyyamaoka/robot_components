# Prove a driver's config works

Every component in robot_components' registry passes like_keras's config conformance kit on its sim driver
(`tests/test_config_conformance.py`). A driver repo (driver_realsense, driver_moteus, driver_hikrobot,
driver_chnspec, ...) proves the same for *its* driver with one test file: its firmware twin by default, the real
device only when asked.

The kit (like_keras CONTRACT §15 A97) runs the component beside a neighbour in a real deployment and checks eight
promises by name: every Config field has a tier; a live field lands within one step with no restart; a restart field
restarts that component alone while the neighbour keeps stepping; a fixed field is refused once running; an atomic
batch with one bad field changes nothing; a dry run changes nothing; the config in effect reads back; the generation
counts applied changes. The restart check reopens your driver (deactivate, then activate): a driver that leaks a
handle or cannot reopen fails there.

## 1. The test file

`tests/test_config_conformance.py` in the driver repo:

```python
"""Our driver inside its robot component passes like_keras's config conformance kit (like_keras A97)."""

import os

import pytest

os.environ.setdefault("BAM_LANE_NO_DEVICES", "1")  # the sim run never opens a device

import robot_components as rc
from robot_components.testing import config_conformance


def sim_component():
    from driver_realsense.firmware_twin import FirmwareTwin  # your repo's twin (driver_<x>.firmware_twin)

    return rc.component(make_driver(FirmwareTwin()))  # however your repo builds its driver over the twin


def test_config_on_the_sim_driver():
    config_conformance(sim_component).check()


@pytest.mark.hardware
def test_config_on_the_real_device():
    config_conformance(lambda: rc.component(make_real_driver())).check()
```

`check()` raises one AssertionError naming every red check and why; `run()` returns
`{check: CheckResult(ok, detail, numbers)}` instead (for `pytest.mark.parametrize` over `like_keras.testing.CHECKS`,
call `config_conformance(...).check(name)`). `config_conformance(factory, samples={...})` replaces the generated
sample for a field (`robot_components.testing.sample_for` grows a number, suffixes a string, adds a utility row,
and changes a diagnostics spec's first float threshold).

## 2. The `hardware` marker: opt in to the real device

`tests/conftest.py`:

```python
import pytest


def pytest_addoption(parser):
    parser.addoption("--hardware", action="store_true", help="also run the tests marked hardware (the real device)")


def pytest_configure(config):
    config.addinivalue_line("markers", "hardware: talks to the real device; runs only with --hardware")


def pytest_collection_modifyitems(config, items):
    if config.getoption("--hardware"):
        return
    skip = pytest.mark.skip(reason="the real device: run with --hardware")
    for item in items:
        if "hardware" in item.keywords:
            item.add_marker(skip)
```

The sim run is every run, CI included:

```bash
cd ~/driver_realsense && env -u VIRTUAL_ENV uv run pytest -q tests/test_config_conformance.py
```

The real device, with it plugged in and nothing else holding it (the process that owns it released):

```bash
cd ~/driver_realsense && env -u VIRTUAL_ENV uv run pytest -q --hardware -m hardware tests/test_config_conformance.py
```

WHY opt-in (2026-12-12): a hardware run restarts the device several times and changes its config; it must never
happen because someone ran the suite. The marker is the repo's own, so `-m "not hardware"` also works.

## What it checks today

The kit checks the component's own Config (its diagnostics thresholds, `dx_period_s`, utilities), with your driver
inside. The *device* config that the `set_config` port carries (exposure, gain, a stream on or off) is judged by
like_keras's judge too (`like_keras.config.check_fields`, robot_components PEP 0012) and pinned by robot_components'
`tests/test_set_config_contract.py` on a fake RGBD driver; your repo's own configure tests stay the proof that the
device takes each value.
