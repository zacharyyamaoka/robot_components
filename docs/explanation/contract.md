# Contract

What goes in, what comes out, and what it refuses. Anything a caller may rely on is written here; anything not
written here may change. Why: [0002](../peps/0002-robot-components.md).

## In

Every `RobotComponent`:

| Port | Type | Delivery |
|---|---|---|
| `set_config` | the type's settings (ServoSettings, CameraSettings) | applied once |
| `request` | `interaction/CommandRequest`: `get_state`, `get_config`, `get_status`, `get_diagnostics`, or a utility's name | applied once |
| `control` | `bool`: enable / disable | held until it changes; enabled by default |

An actuator part (`ServoComponent`) adds `set_state` (`control/ServoCommand`, latest: re-applied every step).

## Out

| Port | Type | When |
|---|---|---|
| `current_state` | ServoState / JointState (a conveyor) / SwitchState (a switch) / CanBusStatus (a CAN bus) / Image / a spectral cube (hyperspectral) | every step |
| `current_config` | the settings as they read back | first step, after a set_config, a utility or a get_config |
| `diagnostics` | `std/DiagnosticRecord` | every `dx_period_s` (1 s by default; every update when run eager), on `get_diagnostics`, and when the status changes; computed by the component from the state it saved |
| `status` | `str`, robot_msgs `std.MODES`, from the state machine ([the cell](cell.md)) | when it changes, or on `get_status` |
| `response` | `interaction/UserResponse` (`done` / `refused`) | the step a request arrives |

Actuators (`ServoComponent`, `ConveyorComponent`, `SwitchComponent`) add `set_state`; a switch re-sends its last accepted
command every step, also after its writer stops (the keep-alive a board watchdog needs, robot_drivers PEP 0003); `CanBusComponent` is read-only (no `set_state`: the servos own the bus's frames); `RgbdCameraComponent` adds `depth`; cameras add
`camera_info`. lk.Component's own `log`, `health`, `metrics` are there
too, and `health` carries the diagnostics' level and code.

## Refuses (and says why)

- A part without a driver, or a driver missing a Protocol call: refused at activate, naming the missing calls.
- `RgbdCameraComponent` over a driver whose `kind` is not `"rgbd"`, `HyperspectralCameraComponent` over one that is
  not `"hyperspectral"`, `CameraComponent` over a hyperspectral one: refused at activate.
- A refused `set_config` / `set_state` (the driver raised): held in `state.refusal`, logged once, never raised; the
  settings that read back are published.
- A `read()` that raises: an `error` diagnostic `ReadFailed`, not a crash.
- An unknown utility: `response.status == "refused"` with the reason.
- While `control` is disabled: a `set_state` or `set_config` is held in `state.refusal` and not applied; a utility
  (dry run included) is answered `refused`. Reads, gets and diagnostics keep running; the status is `maintenance`.
- A diagnostics spec naming a variable or threshold it does not declare: refused when the spec is built.
