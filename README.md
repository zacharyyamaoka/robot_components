# robot-components

<!-- WHY this README is light (Zach, 2026-12-10): it is the repo's map of content — what it is, how to start, where
everything else lives. Its links go to the published docs pages, so they work on GitHub and on the docs home
alike. The depth lives in docs/ (single source of truth); the docs home includes the marked sections
below verbatim (pymdownx.snippets), so they are written once. Headings are the package standard: keep them. -->

<!-- --8<-- [start:overview] -->
**the registry of standard robot components (servo, cameras, conveyor, switch, can_bus) + the base to build your own**

The registry of standard robot components (servo, cameras, conveyor, switch, can_bus) + the base to build your own: component(driver) puts any driver inside its part type's like_keras component on one set of standard robot ports; RobotComponent and PartComponent are the base you subclass for a new one. Driver protocols are plain Python (stdlib + robot_msgs), so a driver never imports like_keras; the component ladder (C0 wraps, C1 ports, C2 RobotDx) proves each type.

📖 **[Docs](https://zacharyyamaoka.github.io/robot_components/)** · [Gallery](https://zacharyyamaoka.github.io/robot_components/gallery/) · [Contract](https://zacharyyamaoka.github.io/robot_components/explanation/contract/) · [Decisions](https://zacharyyamaoka.github.io/robot_components/peps/)
<!-- --8<-- [end:overview] -->

## Install

<!-- --8<-- [start:install] -->
```bash
pip install "robot-components @ git+https://github.com/zacharyyamaoka/robot_components"
pip install "robot-drivers @ git+https://github.com/zacharyyamaoka/robot_drivers"   # only for the quick start's reference driver (IdealServo)
```
<!-- --8<-- [end:install] -->

## Quick start

<!-- --8<-- [start:quickstart] -->
```python
import numpy as np
from robot_msgs.control import ServoCommand
from robot_drivers import IdealServo   # any driver with the ServoDriver calls (plain Python, no like_keras)

from robot_components import component

servo = component(IdealServo("hinge"))   # the registry picks ServoComponent from the driver's config type

command = ServoCommand(name=("hinge",), position=np.array([0.05]))
out = servo.update(set_state=command)

print(type(servo).__name__, out.current_state.position, out.status, out.diagnostics.level)
```

**Extend it:** subclass `PartComponent` (or `RobotComponent` for software), then `register("my_type", MyComponent,
config_type=MyConfig)` or hand-wire `MyComponent(driver=...)` —
[Write your own component](https://zacharyyamaoka.github.io/robot_components/how-to/write-your-own-component/).
<!-- --8<-- [end:quickstart] -->

## Scope

<!-- --8<-- [start:scope] -->
**In scope:**

- **The registry** (`robot_components.registry`): `component(driver)` puts any driver inside its part type's component,
  found from the driver's config type and `kind` (servo, camera rgb / rgbd / hyperspectral, conveyor, switch/light,
  can_bus: `COMPONENT_CLASS`; any other type: the generated wrapper `hardware.part_component`); `register(key, cls,
  config_type=...)` adds your own (`settings_type=` still works). robot_drivers and every driver package stay plain Python: this is the only layer
  that knows like_keras (robot_drivers.component is a deprecated shim over it).
- **The component ladder** (`robot_components.ladder`): C0 wraps, C1 ports (standard ports, set_config read back, a
  utility answered, an actuator's set_state takes effect), C2 RobotDx (io-monitor reads it through its exposed like_keras
  ports, every page field fills, a utility called through like_keras answers). `ComponentRulers` collects them per
  component type. The driver ladder (robot_drivers D0-D3) ends at the Protocol; readiness as a component is judged here.
- `RobotComponent(lk.Component)`: the base of every component of the robotic system, hardware or software, with one
  set of standard ports (in: `set_config`, `request`, `control`; out: `current_state`, `current_config`,
  `diagnostics`, `status`, `response`, `log`, `metrics`). like_keras's Component declares no port (its A75):
  `diagnostics` is the robot's health ("dx"), rolled up with what the runtime saw. Inside it, "the cell": a pure status
  state machine (`transition`, robot_msgs std.MODES) and diagnostics evaluated about once a second.
- `PartComponent`: a driver inside, reached only through its `typing.Protocol` (`robot_components.driver_protocols`,
  stdlib + robot_msgs only, so drivers never import like_keras). `ServoComponent`, `ConveyorComponent` (a belt:
  `set_state` speed in, JointState out), `SwitchComponent` (a relay-switched light: `set_state` on/off in, SwitchState
  out, SwitchConfig's watchdog on `set_config`), `CanBusComponent` (a CAN adapter's bus, read-only: CanBusStatus out,
  CanBusConfig on `set_config`), `CameraComponent`, `RgbdCameraComponent` and `HyperspectralCameraComponent`
  (a spectral cube on `current_state`) on it. Each type's diagnostics are a spec of plain frozen data
  (robot_diagnostics' `ServoDiagnostics`, `CameraDiagnostics`, `RgbdCameraDiagnostics`, `CanBusDiagnostics`; `ConveyorDiagnostics` and
  `HyperspectralCameraDiagnostics`, `SwitchDiagnostics` are this package's until robot_diagnostics has them): `observe` on every read into
  the component's `dx_state`, `diagnose` about once a second.
- The hardware tree, moved from like_keras (A75): `robot_components.hardware` (`hardware`, `PartTree`,
  `part_component`, `serve_hardware`, `attach_hardware`, `place_parts`) and `robot_components.hardware_interface`
  (`serve_hardware_interface`, `attached_hardware_interface`, `AttachedBackend`).

**Out of scope, and where to look instead:**

- The component runtime itself (ports, systems, deployments): [like_keras](https://github.com/zacharyyamaoka/like_keras), domain-free.
- The part types' models: [robot_models](https://github.com/zacharyyamaoka/robot_models). Their outsides (contracts),
  the reference drivers and the driver ladder D0-D3: [robot_drivers](https://github.com/zacharyyamaoka/robot_drivers).
- Vendor drivers: driver_moteus, driver_realsense, driver_obsbot, ... (each conforms to a protocol here without importing it).
<!-- --8<-- [end:scope] -->

## Docs

<!-- --8<-- [start:docs-map] -->
| | |
|---|---|
| [Tutorial](https://zacharyyamaoka.github.io/robot_components/tutorial/) | learn it by doing, simple → complex (the gallery, in order) |
| [How-to](https://zacharyyamaoka.github.io/robot_components/how-to/) | recipes for one goal each |
| [Reference](https://zacharyyamaoka.github.io/robot_components/reference/) | the API, generated from the code |
| [Explanation](https://zacharyyamaoka.github.io/robot_components/explanation/) | why: the [contract](https://zacharyyamaoka.github.io/robot_components/explanation/contract/), the [decisions](https://zacharyyamaoka.github.io/robot_components/peps/) |
<!-- --8<-- [end:docs-map] -->

## Decisions

One record per real decision, in [`docs/peps/`](docs/peps/) (newest first; all of them on the
[docs site](https://zacharyyamaoka.github.io/robot_components/peps/)).

<!-- package-graph:decisions — generated from docs/peps frontmatter by tools/package_graph.py -->
- [0005 · RobotComponent declares the robot domain's log, metrics and diagnostics ports itself, and the hardware tree moved here from like_keras (like_keras A75)](docs/peps/0005-robotcomponent-declares-the-robot-domain-s-log-metrics.md) — accepted, 2026-12-10
- [0004 · The cell's status machine is an SCXML file stepped by robot_state_machine](docs/peps/0004-the-cell-s-status-machine-is-an-scxml-file.md) — accepted, 2026-12-10
- [0003 · The cell's status is a pure state machine on readiness only, and diagnostics are per-type pure-data specs evaluated about once a second](docs/peps/0003-the-cell-s-status-is-a-pure-state.md) — accepted, 2026-12-10
<!-- /package-graph:decisions -->

## Built on

<!-- --8<-- [start:built-on] -->
<!-- package-graph:built-on — generated from package.toml by tools/package_graph.py; edit package.toml -->
| Part | Kind | Used for |
|---|---|---|
| [robot-msgs](https://github.com/zacharyyamaoka/robot_msgs) | ours | the robot ports' message types (ServoState, Image, DiagnosticRecord, CommandRequest) |
| [like_keras](https://github.com/zacharyyamaoka/like_keras) | ours | the component runtime: ports, steps, deployments |
| [robot-state-machine](https://github.com/zacharyyamaoka/robot_state_machine) | ours | stepping the cell's status machine (machines/part_status.scxml) |
| [robot-diagnostics](https://github.com/zacharyyamaoka/robot_diagnostics) | ours | each part type's diagnostics spec and observe / diagnose, run inside the component |
<!-- /package-graph:built-on -->
<!-- --8<-- [end:built-on] -->

## Used by

<!-- --8<-- [start:used-by] -->
<!-- package-graph:used-by — generated from the other packages' built_on by tools/package_graph.py; never hand-edit -->
| Project | Uses it for |
|---|---|
| [robot-drivers](https://zacharyyamaoka.github.io/robot_drivers/) | the Protocol each driver satisfies (D3, driver_protocols.py loaded by path, no like_keras); the deprecated component shim (optional extra `component`) |
<!-- /package-graph:used-by -->
<!-- --8<-- [end:used-by] -->

## License

MIT
