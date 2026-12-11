# The cell: inside a RobotComponent

Zach's drawing of a component, "the cell of the system" (2026-09-04, vault `Projects/bbox-ui/Components/DP -
Component.md`), redrawn from the code. Solid boxes are built; dashed ones are drawn but not built yet.

```mermaid
flowchart LR
  set_config([set_config]) --> config_box
  request([request: get_* / utility]) --> config_box
  request --> state_box
  control([control: bool]) --> sm
  set_state([set_state: actuators]) --> core

  subgraph cell[RobotComponent]
    config_box[("config<br/><code>state.current_config</code>")]
    state_box[("state<br/><code>state.current_state</code>, <code>state.reading</code>")]
    core["my_function()<br/><code>step</code> / a part: <code>driver.read()</code> via its Protocol"]
    dx["diagnostics()<br/><code>evaluate(config.dx, dx_sources())</code><br/>~1 Hz: <code>dx_due</code>"]
    sm["State Machine<br/><code>status.transition</code>"]
    sync["data_sync()"]:::later
    split["data_spliter()"]:::later
    result["result_handler()"]:::later
    core --> state_box
    state_box --> dx
    core -- error --> sm
    dx -- level --> sm
  end

  config_box --> out_config([current_config])
  state_box --> out_state([current_state])
  dx --> out_dx([diagnostics + lk health])
  sm --> out_status([status: std.MODES])
  core --> out_log([log])
  classDef later stroke-dasharray: 5 5,opacity:0.6
```

## Box by box

| In the drawing | In the code | Where |
|---|---|---|
| `set_config` / `get_config` | `set_config` input; `request` with `get_config` | `robot.py` `_config_after`, `_answer` |
| `set_state` / `get_state` | `set_state` (actuator parts); `request` with `get_state` | `servo.py` `act`; `robot.py` `GETS` |
| `data`, `clock` | a type's own inputs; like_keras ticks the component (no clock port) | |
| `(Bool) control` | `control` input, held in `state.control_enabled` (default True) | `robot.py` `forward` |
| `my_function()` | `step` (a part: `act` + `driver.read()` + `observe`) | `robot.py`, `part.py` |
| `diagnostics()` → `dx` | the type's spec (`ServoDiagnostics`, `CameraDiagnostics`, ...: pure data) evaluated by `evaluate` on the saved state, when `dx_due` (Config `dx_period_s`, 1 s by default) | `diagnostics.py`, `part.py` `diagnose_now` |
| State Machine → `status` | `transition(previous, error=, diagnostics_level=, control_enabled=, driver_status=)` | `machines/part_status.scxml`, stepped by `status.py` |
| `config`, `state`, `logs`, `dx`, `status` out | `current_config`, `current_state`, lk `log`, `diagnostics` (+ lk `health`), `status` | `robot.py` |
| `data_sync()`, `data_spliter()`, `result_handler()`, `data` out | not built: needed once a component fuses async inputs | |

## The state machine

First match wins. The rows are an SCXML file, [`machines/part_status.scxml`](https://github.com/zacharyyamaoka/robot_components/blob/main/src/robot_components/machines/part_status.scxml), stepped by [robot_state_machine](https://github.com/zacharyyamaoka/robot_state_machine) (PEP 0004); each row's reason is a WHY comment beside it there.

| # | When | Status |
|---|---|---|
| 1 | the driver's `status()` raised, or said something outside `std.MODES` | `offline` |
| 2 | the driver says `offline` | `offline` |
| 3 | the driver says `initialization` or `software_update` | the driver's |
| 4 | the core raised this step (a read that failed) | `offline` |
| 5 | the last status was `offline` (this step is clean) | `initialization` |
| 6 | `control` is disabled | `maintenance` |
| 7 | the driver says `maintenance` | `maintenance` |
| 8 | the diagnostics were never evaluated | `initialization` |
| 9 | otherwise, whatever the diagnostics' level | `operational` |

A diagnostics `warn` or `error` never changes the status: robot_msgs' modes are readiness, not severity, and the
record's level says how bad it is. The status publishes when it changes (or on `get_status`), and a change also
publishes a fresh diagnostics record, because the record carries the mode.

## Control

`control=False` disables the component until a `True` arrives. Disabled, it never commands its driver: a `set_state`
or `set_config` is refused and held in `state.refusal`, and a utility (dry run included) is answered `refused`. Reads,
gets and diagnostics keep running, and the status says `maintenance`.

## Diagnostics as data

```python
from robot_components import ServoComponent, ServoDiagnostics, Limit
import dataclasses

@dataclasses.dataclass(frozen=True)
class ColdRoomServoDiagnostics(ServoDiagnostics):     # a part extends its type's spec
    min_temperature_c: float = 5.0
    limits: tuple[Limit, ...] = (*ServoDiagnostics().limits,
                                 Limit("temperature", "UnderTemperature", below="min_temperature_c",
                                       message="{value} is under {limit}"))

servo = ServoComponent(driver=driver, dx=ColdRoomServoDiagnostics(), dx_period_s=1.0)
```

Each step saves the newest reading, which is cheap. Once a second, `evaluate(spec, saved)` turns the spec's variables
into numbers and checks its limits, worst first. Angular values show in degrees in the message.
