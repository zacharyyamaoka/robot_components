# Contract

What goes in, what comes out, and what it refuses. Anything a caller may rely on is written here; anything not
written here may change. Why: [0002](../peps/0002-robot-components.md).

## In

Every `RobotComponent`:

| Port | Type | Delivery |
|---|---|---|
| `set_config` | the type's settings (ServoSettings, CameraSettings) | applied once |
| `request` | `interaction/CommandRequest`: `get_state`, `get_config`, `get_status`, `get_diagnostics`, or a utility's name | applied once |

An actuator part (`ServoComponent`) adds `set_state` (`control/ServoCommand`, latest: re-applied every step).

## Out

| Port | Type | When |
|---|---|---|
| `current_state` | ServoState / Image | every step |
| `current_config` | the settings as they read back | first step, after a set_config, a utility or a get_config |
| `diagnostics` | `std/DiagnosticRecord` | every step, computed by the component from the driver's state |
| `status` | `str`, robot_msgs `std.MODES` | when it changes, or on `get_status` |
| `response` | `interaction/UserResponse` (`done` / `refused`) | the step a request arrives |

`RgbdCameraComponent` adds `depth`; cameras add `camera_info`. lk.Component's own `log`, `health`, `metrics` are there
too, and `health` carries the diagnostics' level and code.

## Refuses (and says why)

- A part without a driver, or a driver missing a Protocol call: refused at activate, naming the missing calls.
- `RgbdCameraComponent` over a driver whose `kind` is not `"rgbd"`: refused at activate.
- A refused `set_config` / `set_state` (the driver raised): held in `state.refusal`, logged once, never raised; the
  settings that read back are published.
- A `read()` that raises: an `error` diagnostic `ReadFailed`, not a crash.
- An unknown utility: `response.status == "refused"` with the reason.
