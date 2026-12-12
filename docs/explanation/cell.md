# The cell: inside a RobotComponent

A `RobotComponent` is drawn like a biological cell on purpose. A pure **functional core**, the nucleus, makes every
decision. A **membrane** of typed ports is the only way in or out. Everything that holds state or talks to the outside
world lives in the shell between the two.

<div class="grid" markdown>

<figure markdown>
![Zach's sketch of a component: inputs on the left, a config and a state variable, data_sync, my_function, result_handler, diagnostics and a State Machine inside, outputs config, state, logs, data, dx and status on the right](../assets/cell/component-cell-sketch.png)
<figcaption>The component, as Zach drew it (2026-12-11)</figcaption>
</figure>

<figure markdown>
![A eukaryotic cell with each part labelled by its component analogue: nucleus = functional core, receptors = input ports, membrane = like_keras ports, vesicles = output ports, organelles = helper functions, cell-cycle checkpoints = the state machine, cytoplasm = state and config](../assets/cell/biological-cell.svg)
<figcaption>A eukaryotic cell, each part labelled with its counterpart</figcaption>
</figure>

</div>

| In a cell | In a component | In the code |
|---|---|---|
| **Nucleus**: holds the recipe, decides what gets made | the **functional core**, `my_function()`: pure, no I/O | `step`; a part's `observe`, robot_diagnostics' `diagnose` |
| **Receptors**: only a matching signal binds | **input ports**: only a typed robot_msgs message gets in | `set_state`, `set_config`, `request`, `control` |
| **Membrane**: nothing crosses except through a protein | the **boundary**: like_keras ports, the only way in or out | `RobotComponent`'s standard ports |
| **Vesicles out**: what the cell secretes | **output ports** | `current_state`, `current_config`, `diagnostics`, `status`, `log` |
| **Organelles**: ER, Golgi, mitochondria | **helper functions** around the core | `data_sync()`, `result_handler()`, `diagnostics()` |
| **Cell-cycle checkpoints**: G1 → S → G2 → M, each gated | the **State Machine** → `status` | `machines/*.scxml`, stepped by `status.py` |
| **Cytoplasm**: what the cell holds | **state + config**, held inside, injected from outside | `state.current_state`, `state.current_config` |
| **Tissue**: cells wired to cells, never a cell inside a cell | **the System**: components are atomic, wired from outside | like_keras `System` / `Deployment` |

## The 5Cs on the drawing

Herman Bruyninckx's 5C model splits any robot software into **Computation** (what each activity does),
**Communication** (how data moves between activities), **Coordination** (when, whether, in which mode),
**Configuration** (with what values), and **Composition**, which is how the other four nest. The sketch already
carves along those lines, and every box falls in exactly one concern. Composition is the dashed frame around the
cell: it happens outside, in the System that wires cells together.

![The component sketch with the five concerns shaded: config and set_config blue (Configuration); the port columns on the left and right teal (Communication); my_function, data_sync, result_handler and diagnostics purple (Computation); the State Machine yellow (Coordination); a dashed pink frame around everything (Composition)](../assets/cell/component-cell-5c.svg)

## Two shells: the component and the hardware interface

Functional core / imperative shell is one ring. A robot needs two. The **component** is the inner IO shell: it
holds state and config, runs the state machine, and talks to other components over like_keras ports. The
**hardware interface** is the outer IO shell: the driver that talks to the motor, the bus or the camera.

Drawn as ports and adapters (hexagonal architecture), the driver protocol (`ServoDriver`, `CameraDriver`, ...) is the
*port* on the driven side, and every driver is an *adapter* that plugs into it: the real `MoteusServoPart`, the same
driver running its twin on a robot_models model, or an `IdealServo` / recorded replay. Swapping the adapter never
touches the component. That is why sim → real is one switch, and why the driver ladder ends at **D3 protocol**:
everything above it (wrapping, ports, RobotDx) is this package's job, tested by the
[component ladder](../reference/ladder.md).

![Hexagonal view: an inner hexagon labelled functional core (my_function, observe, diagnose, transition; pure), an outer hexagon labelled component (like_keras ports on the driving side to the left), a ServoDriver protocol port on the right, and outside it the hardware interface with three adapters: real MoteusServoPart, twin on a robot_models model, ideal / replay](../assets/cell/two-shells-hexagonal.svg)
## Prior art

None of this is new, and that is the point. The same shape keeps being rediscovered:

- **Objects as cells.** Alan Kay described Smalltalk's objects as biological cells, or computers on a network,
  that can only talk to each other by message (*The Early History of Smalltalk*, 1993). Here, the ports are the
  messages.
- **Functional core, imperative shell.** Gary Bernhardt (*Boundaries*, 2012): every decision lives in a pure core;
  a thin shell does the I/O. Here, the core is `my_function()`; the shell is the component plus the driver.
- **Hexagonal architecture / ports and adapters.** Alistair Cockburn (2005): the application sits in the middle,
  talks to the world only through ports, and each technology gets an adapter, with a test adapter beside the real
  one. Here, the driver protocol is the port, the driver is the adapter, and the twin is the test adapter.
- **Onion and clean architecture.** Jeffrey Palermo (2008) and Robert C. Martin (2012): concentric rings, with
  every source dependency pointing inward. Here, the import rules that `tests/test_import_direction.py` (in this
  repo) and robot_drivers' `test_plain_python.py` enforce.
- **The 5Cs.** Herman Bruyninckx (KU Leuven): Computation, Communication, Coordination and Configuration as
  separable concerns, with Composition as the operator over the four (above).
- **RobMoSys.** The EU Horizon 2020 project (2017–2021) on composable robot software, built on Bruyninckx's
  separation of concerns: components with explicit service ports, and "early binding of semantics, late binding of
  technology". Here, the protocol fixes the meaning early, and the driver chooses the technology late.
- **Cleanroom box structures.** Harlan Mills et al., IBM (1980s): black box → state box → clear box, pulling hidden
  state out of a function so that it is passed in and handed back. Here, `state` and `config` are injected, never
  hard-coded.

## Redrawn from the code

Zach's earlier drawing of a component, "the cell of the system" (2026-09-04, vault `Projects/bbox-ui/Components/DP -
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
  sm --> out_status([status: ComponentStatus])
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
| State Machine → `status` | `status.step(machine, sm_state, inputs)`, the inputs from `part_inputs(...)` + the type's `machine_inputs()` | `machines/<type>.scxml`, stepped by `status.py` |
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

**One message, three levels (PEP 0009).** `status` is a robot_msgs `ComponentStatus`: where the component is, outer to
inner, `lifecycle / mode.leaf / activity` (`active / operational.ready / running homing.j2`). Lifecycle is like_keras
A88's; mode is the box and leaf the state inside it; activity is `Activity.IDLE` / `RUNNING` / `SUCCEEDED` / `FAILED`
(robot_msgs `StrEnum`s), set with `set_activity(...)` plus a dotted code, a sentence and key values.

**Lazy (the default).** `status` is published only when any of that changes, plus on `get_status`. The ~1 Hz
DiagnosticRecord carries the same mode as its heartbeat, so a consumer that joins late still learns it. While A88 holds
the component out of `active`, its once-a-second `runtime_report` steps the machine instead of `forward`, so a paused
part still says `inactive / maintenance.inactive / idle` and keeps beating.

The part rows, the same in every part machine, are PEP 0003's table, after the lifecycle rows (outer first). First
match wins:

| # | When | Goes to (box › state) |
|---|---|---|
| L | like_keras A88's lifecycle is `finalized` / `error_processing` / `unconfigured` / `inactive` | offline › `finalized` / `error_processing`, initialization › `unconfigured`, maintenance › `inactive` |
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
