---
type: decision
id: "0004"
title: "The cell's status machine is an SCXML file stepped by robot_state_machine"
package: robot_components
status: accepted
date: 2026-12-10
decided_by: Claude (from Zach's ask, 2026-12-10)
supersedes:
superseded_by:
related: ["[[0003-the-cell-s-status-is-a-pure-state]]"]
tags: [decision]
---

# 0004 · The cell's status machine is an SCXML file stepped by robot_state_machine

## Context

PEP 0003 made the cell's status a pure nine-row table, written as `if` statements in `status.py`. Zach, the same
evening: "we need each diagnostics compnent to have like a state machine robot_sm or robot_state_machine ... I guess its
like robot_behaviour_tree ... its something e drop into each component as part of its cell."

## Options

The five proposals, and why the fourth won, are in robot_state_machine's
[PEP 0002](https://github.com/zacharyyamaoka/robot_state_machine/blob/main/docs/peps/0002-a-stock-scxml-engine-stepped-as-a-pure-function.md).

## Decision

The table is `src/robot_components/machines/part_status.scxml`: every row a `<transition event="tick">` on the parent
state `cell`, in the old order, with its WHY as an XML comment. SCXML takes the first enabled row in document order,
so the file reads as the table did. `status.transition` keeps its signature and steps the file with
`robot_state_machine.Machine.step`; it also takes `machine=` so a part type can pass its own rows.

One input moved out of the file: `driver_answered` (status() returned one of std.MODES) is computed in `status.py`,
because the engine's safe expression language has no `not in`, and "is it a MODES string" is a fact about robot_msgs.

## Consequences

- robot_components depends on robot-state-machine (and through it python-statemachine, zero dependencies of its own).
- Same answers: `tests/test_status_machine.py` checks the SCXML machine against the PEP 0003 code, frozen verbatim, on
  every combination of inputs (840 of them).
- Same cost on the hot path: a repeat step is a dict lookup (~1 us); a new combination runs the engine once (~300 us).
