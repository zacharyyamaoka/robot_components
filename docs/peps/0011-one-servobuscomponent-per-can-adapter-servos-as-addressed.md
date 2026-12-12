---
type: decision
id: "0011"
title: "One ServoBusComponent per CAN adapter, servos as addressed channels"
package: robot_components
status: accepted
date: 2026-12-12
decided_by: Zach
supersedes:
superseded_by:
related: []
tags: [decision]
---

# 0011 · One ServoBusComponent per CAN adapter, servos as addressed channels

## Context
The arm's servos were one component each (`ServoComponent` per board, `driver_moteus_owner` one `can<id>` child per
board on a shared adapter), each sending its own query: seven exchanges per tick on one wire, combined in the backend.
Zach, 2026-12-12: "we basically never communciate directly to each servo." "the simplest would be for us to just know
ahead of time which servos are on what bus. that is important hardware information." "you send it to each servo and
then it combines in the backend (feels messy)" "You have a bus. you can always send a message toa single servo on the
bus by address by id basically.." "the happy path is basically like control of all of the servos as well." "we want
out software architecture to reflect the hardware ... have them all communicate with the BusComponent." "we want each
servo to also have its own like diaginstics state and everything." "In reality there is just the 1 component. Ok so
yes in actualy code there should only every be the 1 component. then I guess its just a visualization thing that
different renders can do if they want to show the children essentially. just like robotdx does." Per-servo stays "the
level at which we mock" (the per-board firmware twin).

## Options
Scored in bam_roadmap `reports/architecture-prior-art-m1-2026-12-12.html`, Round 2, "Bus ownership (gap 2)":
- **P1 (chosen, 87):** one `ServoBusComponent` per adapter, servos as addressed channels; per-servo state and
  diagnostics are projections it publishes.
- P5 (80): the bus as a System of an exchange leaf + N servo mailboxes: N+1 components, against "only every be the 1
  component", and a tick of lag.
- P2 (70): keep a component per servo, a shared transport merges their frames: the "combine in the backend" Zach
  rejected.
- P3 (63): the C++ MoteusBus owns the bus: breaks the Python per-servo twin.
- P4 (63): one HardwareInterface per robot: the robot, not the bus, becomes the unit.

## Decision
`src/robot_components/servo_bus.py` (`ServoBusComponent`, `servo_bus_class`) with the `ServoBusDriver` protocol in
`driver_protocols.py`. The class is generated from the channel list (like `hardware.part_class`), because like_keras
ports are class attributes: `set_state` takes one multi-joint ServoCommand, `current_state` is one ServoState with one
stamp, and every channel adds `<joint>__current_state` and `<joint>__diagnostics` (the names the owner deployment
already exposes). One forward = `driver.command` (latch) + `driver.exchange()` (one bounded exchange). A channel's
diagnostics are its own ServoDiagnostics over its own dx_state; `NotHeard` (error) after `Config.not_heard_after`
exchanges in a row without its reply, published at once. A88: `configure` checks protocol + channels.

## Consequences
- One component per adapter in `describe()`; RobotDx can draw `<bus>/<joint>` children from the projections (not done
  in this slice).
- Additive: `ServoComponent`, `place_parts` and the per-part path are untouched; removal is after parity.
- The driver for moteus is driver_moteus `bus_part.MoteusBusPart` (its PEP 0006: the bounded exchange).
- Evidence: `tests/test_servo_bus.py` (frozen first, red). `test_one_exchange_per_tick` green (100 exchanges, 700
  frames; mutation to per-board sends -> 700 exchanges, red). `test_silent_board_costs_only_itself`: every clause green
  except the wall-clock overrun: the per-board firmware twin costs ~3-4 ms CPU per board per 10 ms tick, so seven
  boards take 20-30 ms per exchange with or without the silent board (the bound itself adds no wait: driver_moteus
  tests/test_bus_part.py). See the handoff.
