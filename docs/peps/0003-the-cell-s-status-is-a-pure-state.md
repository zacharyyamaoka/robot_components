---
type: decision
id: "0003"
title: "The cell's status is a pure state machine on readiness only, and diagnostics are per-type pure-data specs evaluated about once a second"
package: robot_components
status: accepted
date: 2026-12-10
decided_by: Claude (from Zach's 2026-12-10 notes)
supersedes:
superseded_by:
related: ["[[0002-robot-components]]", "[[DP - Component]]"]
tags: [decision]
---

# 0003 · The cell's status is a pure state machine on readiness only, and diagnostics are per-type pure-data specs evaluated about once a second

## Context

Zach's 2026-09-04 drawing of a component ("Comopnent is the cell of the system", [[DP - Component]]) puts a State
Machine inside every component. It is fed by Error, diagnostics() and a `(Bool) control` input, and it emits `status`.
Before this record, `RobotComponent` passed the driver's `status()` straight through. It also had no `control` input,
and each part type computed its diagnostics with a hand-written function (`servo_finding`, `camera_finding`) every step,
with the thresholds as flat Config fields.

Zach, Daily Note 2026-12-10, "# robot Diagonistics" and "# RobotComponent":

> "I guess you can almost have like standard CameraDigaoinstics though etc so then all each thing needs to do is kinda
> define the variables for the diagnistics. and then if you want to extend it you can always do that etc. for your
> partiuclar part. So yes for each kinda like standard type it should have its own like CameraDiaginstics which btw is
> basically just like pure data"

> "the standard way I would say is in a component callback on like 1 hz or something you almost trigger it to like
> compute."

> "It has the functional core. and then also like the diagonistics, it also has like a little state machine that emits
> the status, etc. that is kinda what we want to build right now."

## Options

- **Status from severity too** (a diagnostics `error` means `maintenance` or `offline`). This lost because robot_msgs
  defines `MODES` as "Readiness, not severity" (io-diagnostics, DroneCAN). A part that is hot but still working would
  read as not ready, and a consumer could no longer tell which of the two had gone wrong. The record's level already
  carries the severity, published beside the status.
- **A new "disabled" or "error" mode.** This lost because std.MODES has neither, `DiagnosticRecord.mode` refuses any
  other string, and adding one is a robot_msgs change. `maintenance` (DroneCAN: not doing its job, on purpose) covers
  disabled.
- **Specs as code (one function per type, as before).** This lost to Zach's "pure data". A spec is now variables (a
  source path, a reduction from a fixed set, a unit), thresholds (fields) and limits. One `evaluate` runs every type.
- **The evaluator in robot_diagnostics.** That is the right home. But its pure-data rebuild (`dx-state`) had not
  landed, and robot_components may depend on robot_msgs and like_keras only ([[0002-robot-components]]). The
  evaluator is therefore kept small, in the same shape, and is meant to move.

## Decision

`src/robot_components/status.py` (`transition`) is a nine-row first-match table that always returns a `std.MODES`
string. The rows are listed in [the cell](../explanation/cell.md), with a WHY for each in the code. Its only memory is
the previous status: coming back from `offline` passes through `initialization` for one clean step.
`RobotComponent._status` feeds the table and publishes the result when it changes.

`control` is a standard input (`STANDARD_INPUTS`) whose value is held in `state.control_enabled` (True by default).
While it is disabled, the component applies no `set_state`, `set_config` or utility, while reads, gets and diagnostics
keep running.

`src/robot_components/diagnostics.py` holds `ServoDiagnostics`, `CameraDiagnostics` and `RgbdCameraDiagnostics`
(frozen dataclasses), `evaluate(spec, saved)` and `dx_due`. A part's Config carries `dx: <its spec>` and
`dx_period_s` (1.0). Each step saves the reading, and the record publishes when it is due, on `get_diagnostics`, or
when the status changes.

## Consequences

- The thresholds moved: `ServoComponent(driver, max_temperature_c=50)` is now
  `ServoComponent(driver, dx=ServoDiagnostics(max_temperature_c=50))`, and the same holds for `stale_steps` and
  `min_valid_depth_fraction`. `servo_finding` and `camera_finding` are gone, replaced by `evaluate(spec, saved)`.
- `diagnostics` no longer publishes every step in a running system: it publishes about once a second. Eager
  `update()` still produces one record per update, because it has no clock.
- A read that raises now also makes the status `offline` (before, only the diagnostics said `ReadFailed`).
- Evidence: `tests/test_cell.py`, which covers the status table row by row, an exhaustive MODES check, control
  gating, the specs as data, an extended spec, and the cadence in a 50 Hz deployment.
