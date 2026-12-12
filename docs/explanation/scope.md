# Scope

What this package does, and what it leaves to others. Moved here from the README (Zach, 2026-12-11: "really slim it
down... most of the stuff should be in the documentation"); the docs home includes the marked section.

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
