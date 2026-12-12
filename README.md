# robot-components

<!-- WHY a card (Zach, 2026-12-11: "really slim it down... most of the stuff should be in the documentation"; picked
proposal "A · Card"): the README is the cover page — hero, what it is, quick start, built on, used by. Everything else
(scope, docs map, decisions) lives in docs/. The hero is the first gallery example's first figure, copied to
docs/assets/hero.png on every docs build (tools/mkdocs_hooks/hero.py). The docs home includes the marked sections
verbatim (pymdownx.snippets), so they are written once. Headings are the package standard: keep them.
tests/test_readme.py runs the quick start. -->

![robot-components: the first gallery example's result](docs/assets/hero.png)

<!-- --8<-- [start:overview] -->
**the registry of standard robot components (servo, cameras, conveyor, switch, can_bus) + the base to build your own**

📖 **[Docs](https://zacharyyamaoka.github.io/robot_components/)** · [Gallery](https://zacharyyamaoka.github.io/robot_components/gallery/) · [API](https://zacharyyamaoka.github.io/robot_components/reference/) · [Decisions](https://zacharyyamaoka.github.io/robot_components/peps/)
<!-- --8<-- [end:overview] -->

## Quick start

<!-- --8<-- [start:quickstart] -->
```bash
pip install "robot-components @ git+https://github.com/zacharyyamaoka/robot_components" "robot-drivers @ git+https://github.com/zacharyyamaoka/robot_drivers"
```

```python
import numpy as np
from robot_msgs.control import ServoCommand
from robot_drivers import IdealServo   # any driver with the ServoDriver calls (plain Python, no like_keras)

from robot_components import component

servo = component(IdealServo("hinge"))   # the registry picks ServoComponent from the driver's config type

command = ServoCommand(name=("hinge",), position=np.array([0.05]))
out = servo.update(set_state=command)

print(type(servo).__name__, out.current_state.position, out.mode, out.diagnostics.level)
```
<!-- --8<-- [end:quickstart] -->

## Built on

<!-- --8<-- [start:built-on] -->
<!-- package-graph:built-on — generated from package.toml by tools/package_graph.py; edit package.toml -->
| Part | Kind | Used for |
|---|---|---|
| [robot-msgs](https://github.com/zacharyyamaoka/robot_msgs) | ours | the robot ports' message types (ServoState, Image, DiagnosticRecord, CommandRequest) |
| [like_keras](https://github.com/zacharyyamaoka/like_keras) | ours | the component runtime: ports, steps, deployments |
| [robot-state-machine](https://github.com/zacharyyamaoka/robot_state_machine) | ours | each component type's standard state machine (State API v1), which the cell feeds and publishes |
| [robot-diagnostics](https://github.com/zacharyyamaoka/robot_diagnostics) | ours | each part type's diagnostics spec and observe / diagnose, run inside the component |
| [robot-models-lib](https://github.com/zacharyyamaoka/robot_models) | ours | the part models the hardware tree wraps by their Contract (the hardware extra) |
| [robot-drivers](https://github.com/zacharyyamaoka/robot_drivers) | ours | the reference drivers (IdealServo) the quick start and tests run inside a component (dev only) |
<!-- /package-graph:built-on -->
<!-- --8<-- [end:built-on] -->

## Used by

<!-- --8<-- [start:used-by] -->
<!-- package-graph:used-by — generated from the other packages' built_on and pyproject dependencies by tools/package_graph.py; never hand-edit -->
| Part | Kind | Used for |
|---|---|---|
| [driver-chnspec](https://zacharyyamaoka.github.io/driver_chnspec/) | ours | rung D3 (dev only): the part inside its typed component on the standard robot ports |
| [driver-computer](https://zacharyyamaoka.github.io/driver-computer/) | ours | `dev` group |
| [driver-hikrobot](https://zacharyyamaoka.github.io/driver_hikrobot/) | ours | rung D3 (dev only): the typed component on the standard robot ports around the part |
| [driver-iot-relay](https://zacharyyamaoka.github.io/driver_iot_relay/) | ours | `dev` group |
| [driver-moteus](https://zacharyyamaoka.github.io/driver_moteus/) | ours | `dev` group |
| [driver-obsbot](https://zacharyyamaoka.github.io/driver_obsbot/) | ours | rung D3 (dev/docs only): the part inside its typed component on the standard robot ports |
| [driver-realsense](https://zacharyyamaoka.github.io/driver_realsense/) | ours | rung D3 (dev only): the part inside its typed component on the standard robot ports |
| [robot-component-viz](https://zacharyyamaoka.github.io/robot_component_viz/) | ours | `dev` group |
| [robot-drivers](https://zacharyyamaoka.github.io/robot_drivers/) | ours | the Protocol each driver satisfies (D3, driver_protocols.py loaded by path, no like_keras); the deprecated component shim (optional extra `component`) |
| [robot-sdk](https://github.com/zacharyyamaoka/robot_sdk) | ours | dependency |
<!-- /package-graph:used-by -->
<!-- --8<-- [end:used-by] -->

MIT
