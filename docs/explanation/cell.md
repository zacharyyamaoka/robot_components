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
    state_box[("state<br/><code>state.current_state</code>, <code>state.dx_state</code>")]
    core["my_function()<br/><code>step</code> / a part: <code>driver.read()</code> via its Protocol"]
    dx["diagnostics()<br/><code>diagnose(config.dx, state.dx_state, now)</code><br/>~1 Hz: <code>dx_due</code>"]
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
| `my_function()` | `step` (a part: `act` + `driver.read()` + `observe`, then robot_diagnostics' `observe` folds the reading into `state.dx_state`) | `robot.py`, `part.py` |
| `diagnostics()` → `dx` | the type's spec (robot_diagnostics' `ServoDiagnostics`, `CameraDiagnostics`, ...: pure data) judged by `diagnose` over `state.dx_state`, when `dx_due` (Config `dx_period_s`, 1 s by default); the rollup record is published | `diagnostics.py`, `part.py` `diagnose_now` |
| State Machine → `status` | `transition(previous, error=, diagnostics_level=, control_enabled=, driver_status=)` | `machines/part_status.scxml`, stepped by `status.py` |
| `config`, `state`, `logs`, `dx`, `status` out | `current_config`, `current_state`, lk `log`, `diagnostics` (+ lk `health`), `status` | `robot.py` |
| `data_sync()`, `data_spliter()`, `result_handler()`, `data` out | not built: needed once a component fuses async inputs | |

## The state machine

Every component type has its own machine, a W3C SCXML file in
[`machines/`](https://github.com/zacharyyamaoka/robot_components/tree/main/src/robot_components/machines), run by
[robot_state_machine](https://github.com/zacharyyamaoka/robot_state_machine) on a stock statechart engine
(PEP 0004, 0007). The component holds the machine's state in `state.sm_state`. Each step it gives the machine its
context: the part inputs below, plus the type's own (`machine_inputs()`). The machine answers with its next state.

| Machine | Type's own inputs | States inside the five boxes (beyond the part's) |
|---|---|---|
| `part.scxml` (any part: IMU, computer, ...) | — | — |
| `servo.scxml` | `fault_code` (ServoState.fault) | maintenance › `faulted` |
| `camera.scxml` (colour, hyperspectral) | `color_enabled` | operational › `streaming`, `stream_off` |
| `rgbd_camera.scxml` | `color_enabled`, `depth_enabled` | operational › `streaming`, `colour_only`, `depth_only`, `stream_off` |
| `can_bus.scxml` | `bus_state` (CanBusStatus.state) | operational › `active`, `error_warning`, `error_passive`; offline › `bus_off` |
| `conveyor.scxml` | `moving` | operational › `running`, `stopped` |
| `switch.scxml` | `switched_on` | operational › `on`, `off` |
| `robot.scxml` (the whole robot) | counts of parts by status, `homed`, `homing`, `busy` | initialization › `parts_starting`, `needs_homing`, `homing`; operational › `idle`, `busy`; ... |

**The status is the box.** Each machine puts its states inside five boxes named for robot_msgs `std.MODES`
(initialization, operational, maintenance, software_update, offline). The published `status` is the box the state
sits in, so states can be fine-grained inside (`faulted`, `bus_off`) while every consumer still reads the same five
readiness words.

**Lazy (the default).** `status` is published only when the box changes, plus on `get_status`. The ~1 Hz
DiagnosticRecord carries the same mode as its heartbeat, so a consumer that joins late still learns it. A change of
state *inside* a box (`streaming` → `stream_off`) is visible in `current_state`'s `sm_state` and is not a status change.

The part rows, the same in every part machine, are PEP 0003's table. First match wins:

| # | When | Goes to (box › state) |
|---|---|---|
| 1 | the driver's `status()` raised, or said something outside `std.MODES` | offline › `unreachable` |
| 2 | the driver says `offline` | offline › `unreachable` |
| 3 | the driver says `initialization` or `software_update` | initialization › `starting`, software_update › `updating` |
| 4 | the core raised this step (a read that failed) | offline › `read_failed` |
| 5 | the last state was in offline (this step is clean) | initialization › `restarting` |
| 6 | `control` is disabled | maintenance › `disabled` |
| 7 | the driver says `maintenance` | maintenance › `serviced` |
| 8 | the diagnostics were never evaluated | initialization › `awaiting_diagnostics` |
| 9 | otherwise, whatever the diagnostics' level | operational › `ready` (or the type's own) |

A type's own rows sit between them (a servo's fault comes after 7; a bus-off after 4). A diagnostics `warn` or `error`
never changes the status: robot_msgs' modes are readiness, not severity, and the record's level says how bad it is.
`tests/test_status_machine.py` checks every part machine against the PEP 0003 table on all 840 input combinations.

## Control

`control=False` disables the component until a `True` arrives. Disabled, it never commands its driver: a `set_state`
or `set_config` is refused and held in `state.refusal`, and a utility (dry run included) is answered `refused`. Reads,
gets and diagnostics keep running, and the status says `maintenance`.

## Diagnostics as data

The specs and the functions are [robot_diagnostics](https://github.com/zacharyyamaoka/robot_diagnostics)' (its PEP
0002), re-exported by `robot_components.diagnostics`:

```python
from robot_components import ServoComponent, ServoDiagnostics
from robot_diagnostics import Limits
from robot_diagnostics.live import BoxChart
import dataclasses

@dataclasses.dataclass(frozen=True)
class ColdRoomServoDiagnostics(ServoDiagnostics):     # a part extends its type's spec: one more task
    cold: BoxChart | None = BoxChart(source="temperature", unit="Cel", headline="min", min=Limits(warn_low=5.0),
                                     limits_from="his", title="cold board")

servo = ServoComponent(driver=driver, dx=ColdRoomServoDiagnostics(), dx_period_s=1.0)
```

Every read, `observe(spec, state.dx_state, reading, now)` folds the reading into a plain-data `dx_state` kept in the
component's State, which is cheap. Once a second, `diagnose(spec, dx_state, now)` judges every task over its window
(10 s) and the rollup, whose code names the worst task (`Temperature.MaxAboveErrorLimit`), is published; lk's `health`
follows it. A task that cannot judge yet (one stamp is no rate) warns, never reads ok. A servo's saturation and
over-speed caps come from the settings that read back (`ServoDiagnostics.with_settings`). Under eager `update()` the
windows run on wall time (`dx_clock`), since like_keras' eager clock is 0.
