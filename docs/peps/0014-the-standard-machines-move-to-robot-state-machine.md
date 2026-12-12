---
type: decision
id: "0014"
title: "The standard machines move to robot_state_machine; robot_components wires them"
package: robot_components
status: accepted
date: 2026-12-12
decided_by: Zach
supersedes:
superseded_by:
related: ["[[0004-the-cell-s-status-machine-is-an-scxml-file]]", "[[0007-a-state-machine-per-component-type]]", "[[0013-port-api-v1-names-aliases-and-robot-msgs-types-frozen]]"]
tags: [decision]
---

# 0014 · The standard machines move to robot_state_machine; robot_components wires them

## Context

Zach, 2026-12-12: "/goal is stable robot_state_machine package ... the outside contract I think is basically thoose
types and then inside its kinda like a starting set of state machine descriptions we can use for the components ...
and then robot components basically like imports this and then kinda wires them together with the rest of the stuff
there."

The eight machines (`machines/*.scxml`) and the helpers feeding them (`status.py`) lived here since PEP 0004 / 0007.

## Options

- **Move them to robot_state_machine, which freezes each type's inputs and answer as State API v1 (its PEP 0003);
  keep `robot_components.status` as a re-export. Chosen.** One package owns a machine and its contract; this one owns
  ports and wiring (Port API v1, PEP 0013). No caller changes.
- **Keep them here and version them with Port API v1.** Mixes two contracts in one version number: a new servo fault
  state would need a robot_components release, and a script or viewer that only runs a machine would need like_keras.

## Decision

- `src/robot_components/machines/` and `tests/test_status_machine.py` are removed; they live in robot_state_machine
  (`machines/`, `tests/test_standard_machines.py`).
- `robot_components.status` re-exports `robot_state_machine.standard` (`machine`, `part_inputs`, `robot_inputs`,
  `step`, `transition`, `MACHINES`, `DRIVER_OWNED`). A type still names its machine by file (`machine = "servo.scxml"`).
- Dependency pinned to `robot-state-machine>=1,<2`.
- `tests/test_state_api.py` checks the wiring: every stock RobotComponent, on its sim driver, names a State API v1
  machine and feeds it exactly that type's frozen inputs, in order and of the frozen types.

## Consequences

- A new or changed machine is a robot_state_machine release; robot_components changes only when a type's inputs do
  (its `machine_inputs()`), and test_state_api.py says so.
- The generated parts (gripper, encoder, compute, ...) are not RobotComponents and run no machine yet.
