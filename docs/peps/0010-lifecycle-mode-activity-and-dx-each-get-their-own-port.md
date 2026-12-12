---
type: decision
id: "0010"
title: "lifecycle, mode, activity and dx each get their own port; ComponentStatus is the value a component holds"
package: robot_components
status: accepted
date: 2026-12-12
decided_by: Zach
supersedes: "[[0009-status-is-one-componentstatus-lifecycle-mode-activity]]"
superseded_by:
related: ["[[0007-a-state-machine-per-component-type]]", "[[0005-robotcomponent-declares-the-robot-domain-s-log-metrics]]"]
tags: [decision]
---

# 0010 · lifecycle, mode, activity and dx each get their own port; ComponentStatus is the value a component holds

## Context

PEP 0009 (that morning) put all three levels in one `status` message. Zach, the same day, in the lifecycle session:

> "Who reads the mode and lifecycle? I feel that actually other machines reach that. wheres no other machines should be
> reading the diagonsitics which are design for humans so for that reason I want to split thoose... I guess we can just
> have a lifecycle port a mode port and an activity port honestly lol at this point. thoose are our 3 main levels of the
> component state." ... "ok lifecycle, mode, activity, dx each get their own port...."

And then here:

> "if each of them fire lazy, than internally we can hold a component status which is just like a type that kinda
> hodls the current value for each of thoose things... (so no need to depreciate)"

## Options

- **Keep 0009's one `status` message.** Every reader gets all three levels whether it needs them or not, and a
  machine that waits for an activity wakes on every mode change.
- **Three records, each with its own stamp.** like_keras already stamps every value on a port; for lifecycle and
  mode a record adds nothing but a second stamp.
- **`lifecycle` and `mode` as plain words (`Out(str)`, robot_msgs `Lifecycle` / `Mode` values), `activity` as a
  small record (robot_msgs 0.43 `ActivityStatus`: word + dotted code + message + key values), each published only when
  it changes. Chosen.** Activity is a record because its detail (`homing.j2`) is machine-usable.

## Decision

- RobotComponent's outputs are `current_state`, `current_config`, `diagnostics`, `lifecycle`, `mode`, `activity`,
  `response`, `log`, `metrics`. The `status` port is gone.
- **Machines read `lifecycle`, `mode` and `activity`; people read `diagnostics` (dx).** DiagnosticRecord keeps its
  `mode` field filled for people (its layout is fixed), but nothing should decide on `diagnostics.mode`.
- The dx port keeps its name `diagnostics`. PEP 0005 settled that "dx" names it, and io-monitor, sim2real and
  robot_dashboards wire it by that name. Renaming only that one would change no reader's behaviour.
- Each of the three is lazy: sent when its own value changes, plus on `get_status`, which re-sends all three. The
  ~1 Hz dx record stays the heartbeat. While like_keras A88 holds the component out of `active`, `runtime_report` steps
  the machine and sends whichever changed (PEP 0009's lifecycle rows, unchanged).
- **`component.status` is a robot_msgs `ComponentStatus`**, built from what the three ports last said (plus the
  machine's leaf): the value the component holds. It is not published. A viewer rebuilds the same thing from the
  three streams.

## Consequences

- Readers of `status.mode` read the `mode` port. robot_component_viz files the three under Overview.
- Evidence: `tests/test_cell.py` (`test_lifecycle_mode_and_activity_each_have_their_own_port_...`,
  `test_a_utility_..._sets_its_activity`, `test_a_deactivated_component_...`); robot_msgs `tests/test_activity_status.py`.
