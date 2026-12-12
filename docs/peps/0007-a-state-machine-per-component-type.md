---
type: decision
id: "0007"
title: "A state machine per component type, its state kept in sm_state, its box published lazily as the status"
package: robot_components
status: accepted
date: 2026-12-11
decided_by: Claude (from Zach's notes, 2026-12-11)
supersedes:
superseded_by:
related: ["[[0003-the-cell-s-status-is-a-pure-state]]", "[[0004-the-cell-s-status-machine-is-an-scxml-file]]"]
tags: [decision]
---

# 0007 · A state machine per component type, its state kept in sm_state, its box published lazily as the status

## Context

Zach, 2026-12-11, on PEP 0004's single machine:

> "the robot component would hold the state machine state basically in a thing. We can call it like SM state ... it's
> just up for the component to kind of pass it the events, I guess, and the inputs, just provide it the context ...
> just like the behavior tree, where our role is just to provide the state machine with context."

> "Only on changes do we basically emit it, I think, then. ... I think our preferred one should be lazy."

> "can you please basically then make a state machine for kind of all of our standard robot part types? And even like
> the robot itself type thing."

## Options

- **One machine for every part (PEP 0004).** It reads the same everywhere, but its states are just the five
  std.MODES, so there is nowhere to say *why*: a faulted servo, a camera with colour off on purpose, a bus-off.
- **A machine per type whose states are new statuses** (`faulted` as a status). Lost: `DiagnosticRecord.mode` refuses
  anything outside std.MODES, and every consumer would have to learn every type's words.
- **A machine per type, states nested inside five std.MODES boxes; status = the box.** *(chosen)* Fine-grained inside,
  the same five words outside, and no robot_msgs change.

How often to publish: per tick (wasteful, and status rarely changes), on the 1 Hz diagnostics tick (late by up to a
second), or lazily on change. Lazy wins: it is immediate and silent when nothing happens. The 1 Hz record already
carries the mode, so it doubles as the heartbeat.

## Decision

- `machines/<type>.scxml` for part, servo, camera, rgbd_camera, can_bus, conveyor and switch, plus robot.
- `RobotComponent.machine` names the file and `machine_inputs()` gives the type's own context. `state.sm_state` keeps
  the machine's state.
- `status.step(machine, sm_state, inputs) -> (sm_state, status)`, with the status equal to `Machine.box_of(state)`.
  The machine is checked at load, so its boxes are exactly std.MODES.
- `status` is published when the box changes and on `get_status`.
- The robot machine composes its parts' statuses (`robot_inputs`), together with homing and a running task. It has no
  component yet: it is the shape a robot-level component steps.
- `transition()` (PEP 0003's call) stays and answers from `part.scxml`. `part_status.scxml` is gone.

## Consequences

- New behaviour: a servo whose board latched a fault (`ServoState.fault` != 0) is `maintenance` › `faulted` until the
  code clears. Before this it stayed `operational`, with only the record saying `ServoFault`.
- Evidence:
  - `tests/test_status_machine.py`: every part machine against the frozen PEP 0003 table, on all 840 input
    combinations; the part rows are in the same order in every machine; the type rows and the robot rollup.
  - `tests/test_cell.py::test_the_servo_keeps_its_machine_state_and_publishes_status_only_when_the_box_changes`.
