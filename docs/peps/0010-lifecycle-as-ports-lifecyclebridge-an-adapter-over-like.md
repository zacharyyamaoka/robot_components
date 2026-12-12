---
type: decision
id: "0010"
title: "lifecycle as ports: LifecycleBridge, an adapter over like_keras A88's verbs, never a second lifecycle"
package: robot_components
status: accepted
date: 2026-12-12
decided_by: Zach
supersedes:
superseded_by:
related: ["[[0009-status-is-one-componentstatus-lifecycle-mode-activity]]", "[[Decisions/like_keras/A88|like_keras A88 component lifecycle]]"]
tags: [decision]
---

# 0010 · lifecycle as ports: LifecycleBridge, an adapter over like_keras A88's verbs, never a second lifecycle

## Context

like_keras A88 (accepted 2026-12-12) gave components a ROS 2 managed lifecycle driven from Python
(`deployment.lifecycle.set`, Nav2-style managers) and from a shell (`lk lifecycle`). A behaviour tree, or any upstream
component, still had no way to ask for a transition: it can only send messages. A88 §9 left exactly this open:
"lifecycle ports (proposal 4, later as an adapter on these verbs)".

Zach, 2026-12-12, on like_keras `reports/component-lifecycle-proposals-2026-12-12.html`: proposal 4 **as an adapter
over A88's verbs, never a second lifecycle**. (A88 itself: "I like the 1 optional hooks that feels like what unity
does. we keep our fundamental classes pure"; "so yes I agree with 1 and 3".)

## Options

- **Lifecycle ports on every component** (a `lifecycle_request` input on RobotComponent). Every component's surface
  grows, the transition would be applied by the component it changes (it cannot deactivate itself mid-step and still
  answer), and it would duplicate A88's table. Rejected: a second lifecycle by another name.
- **A bridge that keeps its own state machine** (reads requests, tracks states, calls hooks). Rejected for the same
  reason: two tables drift.
- **One `LifecycleBridge` component that only calls A88's verbs.** Chosen.

## Decision

`robot_components.lifecycle_bridge.LifecycleBridge` (a plain like_keras Component, like `ReadySignal`):
`lifecycle_request: In("std/LifecycleRequest", fresh=True, optional=True)` and
`lifecycle_response: Out("interaction/UserResponse")`.

- **Message (robot_msgs 0.42, `std/LifecycleRequest`):** a `UserRequest` (request_id, source, text) plus `kind`
  (component | manager), `target` (a dotted path or a manager name), `verb` (A88's five transitions, or the five
  manager verbs), byte-identical to `like_keras.managed.TRANSITIONS` / `MANAGER_VERBS` (a test cross-checks them).
  ROS 2 `lifecycle_msgs/ChangeState` and Nav2 `ManageLifecycleNodes` in one record.
- **Reply: the request stream's own `UserResponse`**, not a new type and not ComponentStatus: `done` or `refused`,
  `request_id` echoed, the state reached in `header.meta` (`state` for a component, `state.<path>` per manager member;
  A59's utility_response convention). ComponentStatus has no request id and holds one component. Ports are named
  `X_request` / `X_response` so like_keras A74's `lk call` pairs them and matches by id unchanged.
- **A component verb** is `deployment.lifecycle.set(target, verb)` called inside the bridge's step; A88 lands it at
  that step's boundary (deterministic under lockstep). Answered at the bridge's next step from the state actually
  reached: `done`, or `refused` if a hook raised at the boundary. An illegal edge or unknown path is refused at once
  with A88's own text.
- **A manager verb** is the deployment's own manager's method, run on one worker thread off the step and answered at
  the first step after it returns (see "What like_keras is missing").
- One answer per `request_id` (a tree leaf that repeats its request while it waits is answered once); the final word
  only (`done` / `refused`), one answer per step, oldest first.

The bridge keeps no lifecycle state, has no transition table and calls no hook.

## What like_keras is missing (reported, not worked around in like_keras)

1. **No public way from a running component to `deployment.lifecycle`.** A component gets its Deployment's `live`
   (`ComponentState.live`, A56) but `Live` keeps the deployment private. The bridge uses the narrowest existing seam,
   `component._lk.live._deployment.lifecycle`, in one function (`lifecycle_of`). Fix in like_keras: a public
   `Live.lifecycle` (or `ComponentState.lifecycle_api`), then only `lifecycle_of` changes.
2. **Manager verbs are not step-safe.** Asked from inside a step, each `set` a manager makes is deferred to the
   boundary while the manager reads its members' states synchronously between them. Measured on like_keras 3b1d776
   (lockstep, 100 Hz): `reset()` in a step leaves the member `inactive`, not `unconfigured` (it only paused);
   `startup()` from `unconfigured` raises `activate refused: it is unconfigured`, its roll-back `cleanup` is refused
   too, and the queued `configure` still lands, leaving the member `inactive`. So the bridge runs manager verbs off the
   step, where each `set` waits for its member's group as A88 intends; the cost is that under lockstep the step a
   manager verb lands at depends on thread timing. Fix in like_keras: a manager verb asked inside a step runs whole at
   the boundary (as a deferred `set` does), then the bridge drops its worker thread.
3. **A refusal at the step boundary is only logged** (`_transition_later`). The bridge reports that the state was not
   reached and points at the deployment's log, but cannot quote the hook's error.
4. dora: A88 has no cross-process transitions, so on dora every request is refused with A88's text.

## Consequences

- A tree leaf drives the lifecycle with one message and waits for its own `request_id`; a shell drives the same
  ports with `lk call <deployment> lifecycle_request '{...}'`.
- A request that deactivates the bridge itself is applied but never answered (the bridge is no longer stepped).
- Evidence: `tests/test_lifecycle_bridge.py` (committed red first), `examples/plot_02_lifecycle_bridge.py`; robot_msgs
  `tests/test_lifecycle_request.py`.
