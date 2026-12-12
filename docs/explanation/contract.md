# Contract

What goes in, what comes out, and what it refuses. Anything a caller may rely on is written here; anything not
written here may change. Why: [0002](../peps/0002-robot-components.md).

```mermaid
flowchart LR
  given([set_config, request, control, set_state]) --> comp[RobotComponent over a driver]
  comp --> out([current_state, current_config, diagnostics, status, response])
  comp -.-> refused{{refused: missing driver call, wrong camera kind, disabled control, unknown utility}}
```

## In

Every `RobotComponent`:

| Port | Type | Delivery |
|---|---|---|
| `set_config` | the type's config (ServoConfig, CameraConfig; robot_msgs 0.37 renamed them from `*Settings`): None fields = leave as is; `header.meta` `atomic` / `dry_run` / `request_id` | applied once |
| `request` | `interaction/CommandRequest`: `get_state`, `get_config`, `get_status`, `get_diagnostics`, or a utility's name | applied once |
| `control` | `bool`: enable / disable | held until it changes; enabled by default |

An actuator part (`ServoComponent`) adds `set_state` (`control/ServoCommand`, latest: re-applied every step).

## Out

| Port | Type | When |
|---|---|---|
| `current_state` | ServoState / JointState (a conveyor) / SwitchState (a switch) / CanBusStatus (a CAN bus) / Image / a spectral cube (hyperspectral) | every step |
| `current_config` | the config as it reads back (what is in effect); `header.meta["apply"]` = each field's tier, `["generation"]` | first step, after a set_config, a utility or a get_config |
| `diagnostics` | `std/DiagnosticRecord` | every `dx_period_s` (1 s by default; every update when run eager), on `get_diagnostics`, and when the status changes; computed by the component from the state it saved |
| `lifecycle` | `str`, a robot_msgs `Lifecycle` word (like_keras A88) | when it changes, or on `get_status` |
| `mode` | `str`, a robot_msgs `Mode` word: the box the state machine sits in ([the cell](cell.md)) | when it changes, or on `get_status` |
| `activity` | robot_msgs `ActivityStatus`: idle, running, succeeded, failed + a dotted `code`, `message` and key values (`set_activity`; a utility sets it) | when it changes, or on `get_status` |
| `response` | `interaction/UserResponse` (`done` / `refused`); for a set_config, `header.meta["outcomes"]` per field and `["generation"]` | the step a request or a set_config arrives |

Actuators (`ServoComponent`, `ConveyorComponent`, `SwitchComponent`) add `set_state`; a switch re-sends its last accepted
command every step, also after its writer stops (the keep-alive a board watchdog needs, robot_drivers PEP 0003); `CanBusComponent` is read-only (no `set_state`: the servos own the bus's frames); `RgbdCameraComponent` adds `depth`; cameras add
`camera_info`. lk.Component's own `log`, `health`, `metrics` are there
too, and `health` carries the diagnostics' level and code.

## set_config: one or many, atomic or not, with feedback (docs/peps/0006)

- **One or many.** A config message's None fields mean "leave as is": set every field once at startup, then only the few
  that change. A field already in effect is `unchanged` and never reaches the driver.
- **Atomic by default.** All fields apply or none does; on a refusal the previous config stays (the driver's
  `configure` checks everything before it changes anything). `header.meta = {"atomic": "false"}` applies field by field
  (best effort); `{"dry_run": "true"}` validates each field without applying anything.
- **Feedback.** `response.header.meta["outcomes"]` is `[[field, outcome, reason], ...]` in request order (the message's
  field order), outcome one of `applied`, `restarted`, `unchanged`, `refused` (a dry run says the same words for what
  would happen, with `["dry_run"]` true, as like_keras' ConfigUpdate); `["generation"]` counts set_configs that changed something; `current_config` then publishes what is in
  effect, read back. `{"request_id": ...}` is echoed. A refusal never raises.
- **Tiers.** Each field is `live` (applied while running), `restart` (the component restarts only its own driver or
  stream: nothing else pauses) or `fixed` (rebuild / redeploy it). A driver declares them in its config's
  `header.meta["apply"]`; else a part's stream fields (`frame_rate`, `color_enabled`, `depth_enabled`) restart and the
  rest are live, and a software component's are fixed unless it overrides `apply_config`. Published on
  `current_config` and answered on `request` `get_config`.
- **A stream switched off** (CameraConfig `depth_enabled` False) is a declared port that sends nothing; the
  diagnostics treat it as off on purpose (no depth check, no stale stamp) until a set_config turns it back on.

## Refuses (and says why)

- A part without a driver, or a driver missing a Protocol call: refused at activate, naming the missing calls.
- `RgbdCameraComponent` over a driver whose `kind` is not `"rgbd"`, `HyperspectralCameraComponent` over one that is
  not `"hyperspectral"`, `CameraComponent` over a hyperspectral one: refused at activate.
- A refused `set_config` / `set_state` (the driver raised): held in `state.refusal`, logged once (a set_config at
  warning: the sender's mistake, answered field by field), never raised; the config that reads back is published.
- A `read()` that raises: an `error` diagnostic `ReadFailed`, not a crash.
- An unknown utility: `response.status == "refused"` with the reason.
- While `control` is disabled: a `set_state` or `set_config` is held in `state.refusal` and not applied; a utility
  (dry run included) is answered `refused`. Reads, gets and diagnostics keep running; the status is `maintenance`.
- A diagnostics spec naming a variable or threshold it does not declare: refused when the spec is built.
