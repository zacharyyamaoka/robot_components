---
type: decision
id: "0005"
title: "RobotComponent declares the robot domain's log, metrics and diagnostics ports itself, and the hardware tree moved here from like_keras (like_keras A75)"
package: robot_components
status: accepted
date: 2026-12-10
decided_by: Zach
supersedes:
superseded_by:
related: ["[[0002-robot-components]]", "[[0003-the-cell-s-status-is-a-pure-state]]", "[[Decisions/like_keras/A75|like_keras CONTRACT §15 A75]]"]
tags: [decision]
---

# 0005 · RobotComponent declares the robot domain's log, metrics and diagnostics ports itself, and the hardware tree moved here from like_keras (like_keras A75)

## Context

Until like_keras A75 every `lk.Component` had three facility ports, `log`, `health` and `metrics`, filled by the
runtime; RobotComponent set `health` from its `diagnostics` (0002). Zach, 2026-12-10:

> "the base like keras Component shouldn't declare any ports by default in my view that should be completely up to the
> domain. What I am suggesting is a RobotComponent that defines all of the standard ports for the robotics domain"

> "I just want to keep it completely empty though. maybe someone wants to call them something else for example in
> robotics domain we call health like dx"

> "yes go fully domain owned get rid of facilities"

> "RobotComponent actually 100% needs to [live] in our domain because we get the robot_msgs and like keras should not
> depend on robot_msgs!!!"

## Options

- **An opt-in `lk.Facilities` base in like_keras.** Rejected by Zach ("I wouldn't even have this here").
- **Keep `health` as a RobotComponent port beside `diagnostics`.** Two ports saying one thing; Zach's name is dx.
- **RobotComponent declares `diagnostics` (the health, "dx"), `log` and `metrics`, and fills them from like_keras's
  domain-neutral hooks.** Chosen.

## Decision

`RobotComponent` (`src/robot_components/robot.py`) declares `log` (std/LogRecord) and `metrics` (std/Metrics) beside the
standard ports of 0002; `diagnostics`, `log` and `metrics` are monitor streams (`lk.Out(..., monitor=True)`), so `lk
top` reads them. `diagnostics` rolls up what like_keras's health facility did (CONTRACT §15 A22's rule, now
`runtime_condition` + `_rolled`, applied to the record `_diagnose` publishes about once a second): an exception in the step is error `Exception` for good (`forward_raised`), a logged
error `ErrorLogged` until a report period with none (`log_record`, `runtime_report`), a stale input `InputStale`,
skipped ticks `Overrun`, a warning `WarningLogged`; the worse of that and the component's own finding wins, a tie keeps
the component's code.

like_keras's robot adapter moved here unchanged but for its imports: `like_keras.part` -> `robot_components.hardware`
(its generated class renamed `ContractPart`, since `PartComponent` names the driver-Protocol base here) and
`like_keras.hardware_interface` -> `robot_components.hardware_interface`. Its parts declare `log` and a monitored
`diagnostics` of their own.

## Consequences

- like_keras imports no robot package at all (its AST gate covers the whole of src/like_keras, no exception).
- Two pinned import exceptions here (`tests/test_import_direction.py` `MOVED`): `hardware.py` looks up robot_models'
  contracts lazily, `hardware_interface.py` uses numpy (robot_msgs' own dependency).
- Evidence: `tests/test_a75_robot_ports.py` (written first): the roll-up on a lockstep deployment, the log and metrics
  ports, the hardware tree in process and attached with the moteus twin.
