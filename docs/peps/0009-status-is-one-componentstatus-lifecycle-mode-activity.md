---
type: decision
id: "0009"
title: "status is one ComponentStatus: lifecycle / mode.leaf / activity, published lazily on one port"
package: robot_components
status: superseded
date: 2026-12-12
decided_by: Zach
supersedes:
superseded_by: "[[0010-lifecycle-mode-activity-and-dx-each-get-their-own-port]]"
related: ["[[0007-a-state-machine-per-component-type]]", "[[Decisions/like_keras/A88|like_keras A88 component lifecycle]]"]
tags: [decision]
---

# 0009 · status is one ComponentStatus: lifecycle / mode.leaf / activity, published lazily on one port

## Context

Zach, Daily Note 2026-12-12 ("Heirarical state machine"):

> "I feel like all of the things life cycle, status, activity each of thoose can emit the fixed level and then the
> message and optional key values ... Ok for now I think we can emit via a single port, but we can really easily just
> split things out into seperate things later if we need ... at any moment we can basically know exactly where it is in
> that heriical state machine ... Lifecycle outer / mode/readiness / Activity ... activity levels are within each mode."

He agreed the activity vocabulary is the standard idle / running / succeeded / failed and the detail is a fixed header
plus a free code, message and key values (the DiagnosticRecord pattern).

## Options

- **Three ports** (lifecycle, status, activity), each a flat value. Interface segregation: a reader takes only what it
  needs. Rejected for now (Zach: "having so many interfaces does make it a bit hard to read"); split later if a reader
  needs one level only.
- **Keep `status` a str and put activity in the log as events.** Loses "exactly where it is" in one read, and a
  decision inside the deployment would read the log.
- **One `std/ComponentStatus` (robot_msgs 0.40) on `status`, outer to inner.** Chosen.

## Decision

`status` is `Out("std/ComponentStatus")`: `lifecycle` (like_keras A88's ROS 2 states), `mode` + `leaf` (the type's
SCXML machine, PEP 0007), `activity` (BehaviorTree.CPP's NodeStatus, lower case) with a dotted `code`, a `message` and
key values in `header.meta`. `where` reads it as one line: `active / operational.ready / running homing.j2`.

- A component says what it does with `set_activity(Activity.RUNNING, code, message, **values)` (robot_msgs 0.41
  `StrEnum`s `Lifecycle`, `Mode`, `Activity`: Zach 12-12, "you should be using an enum"; a member is its word, so the
  wire and readers comparing with "running" are unchanged); a utility it runs sets
  `succeeded` / `failed` with the utility's name as the code (a dry run sets nothing).
- `running` lives only inside `operational`: leaving operational mid-task turns it into `failed`, message
  `interrupted: <mode>.<leaf>`.
- Lazy: sent when anything but the stamp changed, or on `get_status`. The ~1 Hz DiagnosticRecord keeps carrying the
  mode as the heartbeat.
- `lifecycle` is `active` from `forward` (it only runs while active). While like_keras A88 holds a component in
  another state, `runtime_report` (still ~1 Hz) steps the machine with the `lifecycle` input. Its rows come first in
  every part machine: unconfigured -> initialization.unconfigured, inactive -> maintenance.inactive, finalized /
  error_processing -> offline.<same>. The 1 Hz record keeps beating in that mode (agreed with the A88 lane 12-12).
- A88 reserves `configure` as a hook name, so the hardware tree's settings input is now `set_config` (like_keras's
  `set` verb follows, like_keras fb7bff5).

## Consequences

- Readers of the old str read `status.mode`. robot_component_viz files `std/ComponentStatus` under Overview.
- Evidence: `tests/test_cell.py` (`test_status_says_where_the_component_is_...`, `test_a_utility_..._sets_its_activity`,
  `test_activity_is_the_standard_vocabulary`); robot_msgs `tests/test_component_status.py`.
