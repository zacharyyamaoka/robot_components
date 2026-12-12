---
type: decision
id: "0006"
title: "set_config is one message with None = leave as is, atomic by default (header.meta atomic / dry_run), answered per field with a generation, and every config field declares a live / restart / fixed tier"
package: robot_components
status: accepted
date: 2026-12-11
decided_by: Zach
supersedes:
superseded_by:
related: ["[[0002-robot-components]]", "[[0003-the-cell-s-status-is-a-pure-state]]", "[[Decisions/driver_realsense/0005-the-realsense-depth-stream-switches-live|driver_realsense 0005]]"]
tags: [decision]
---

# 0006 · set_config is one message with None = leave as is, atomic by default (header.meta atomic / dry_run), answered per field with a generation, and every config field declares a live / restart / fixed tier

## Context

RobotComponent already had `set_config` (In) / `current_config` (Out) and the `read_config` / `apply_config` hooks, but
a set_config said nothing back except the read back, it was all or nothing only because a driver happened to check
first, and nothing told a caller which fields it could change without stopping the part. Zach, 2026-12-11:

> "For robot messages ... right now you've introduced this term of settings. Can we maybe get rid of settings though? I
> think settings are just configuration."

> "all configuration settings ... you should basically be able to set at any time"

> "it shouldn't affect the other components at all ... very decentralized"

> "give the option that we can set one or many configurations ... whether it's like atomic ... of course we want
> feedback"

> "the component should probably say which ... configurations ... can be tuned live versus require the component to
> stop ... show that as ... metadata"

> "verify this works ... try doing it on the RealSense camera and see like, can we turn on and off a port streaming
> basically."

And the design he agreed to earlier: ports never appear or disappear; a switched-off stream is a declared port that
sends nothing; `current_config` says it is off; diagnostics treat it as off on purpose, not stale; `set_config` turns it
back on. A config change never causes motion.

## Options

1. **One config message, None = leave as is, flags in `header.meta`** (chosen): `atomic` (default true), `dry_run`,
   `request_id`; per-field outcomes and a generation on the existing `response` port; tiers in
   `current_config.header.meta["apply"]` and in the `get_config` answer. No new port, no new message type.
2. **A dedicated `ConfigRequest` / `ConfigResponse` message pair** in robot_msgs (fields: changes, atomic, dry_run;
   outcomes as a typed list). Lost: a second shape of the same config for every part type, and a robot_msgs change for
   what `header.meta` already carries; the per-field rows are plain data any reader parses.
3. **New ports** (`set_config_dry_run`, `config_tiers`): lost to the standard-ports rule (the same ports on every
   component; "a new verb is never a new port", robot.py).
4. **Tiers as a robot_msgs field** on every config type: lost: one more field on four messages for metadata a
   component, not a camera, owns; a driver still declares its own through the same `header.meta["apply"]`.
5. **Ports that appear / disappear with a stream**: rejected by Zach's earlier call (a declared port that sends nothing).

## Decision

`robot_components/robot.py` (`RobotComponent._set_config`, `_config_answer`, `_stamped`, `config_tiers`,
`default_tier`, `field_problem`): a set_config's non-None fields, in the message's field order, are each checked
(`fixed` tier, unsupported = reads back None, already in effect = `unchanged`), then applied in one `apply_config` call
(atomic: all or none; on a refusal the read back is published and every field says why, the culprit by name) or one call
per field (`atomic: "false"`), or not at all (`dry_run: "true"`: `applied` / `restarted` / `refused` per field, what
would happen, with `dry_run` true in the response; amended 2026-12-11 from `would_apply` / `would_restart` to like_keras
A80 ConfigUpdate's words, since like_keras is the core).
`response` carries `outcomes` = `[[field, outcome, reason], ...]`, `generation` (set_configs that changed something),
`atomic`, `dry_run`, `apply`; `current_config` carries `apply` and `generation`. A refusal is held in `state.refusal` and
logged at warning (a sender's mistake, not this component's fault), never raised. Tiers: the driver's declaration
(`header.meta["apply"]` of what `settings()` returns), else `PartComponent.default_tier` (`frame_rate`, `color_enabled`,
`depth_enabled` restart, the rest live) or, for a software component, fixed unless it overrides `apply_config`.
`camera.py` (`RgbdCameraComponent.dx_spec` / `dx_reading`): while `current_config.depth_enabled` is False the depth check
is dropped and a colour-only read is judged as colour; the `depth` port sends nothing.

Settings vocabulary is Config here too (robot_msgs 0.37): port types `sensor/CameraConfig`, `control/ServoConfig`,
`control/SwitchConfig`, `control/CanBusConfig`; `register(key, cls, config_type=)` (`settings_type=` kept as its
deprecated spelling).

## Consequences

- One message does startup (every field) and tuning (one field); a tuner learns per field what happened and whether it
  may change a field live, from the same ports every component has.
- "Restart" is scoped to the component's own driver or stream (decentralised: the like_keras deployment, other parts and
  the attach socket keep running); its gap is the driver's (driver_realsense measures it on the real D405).
- Naming the culprit in an atomic refusal matches field names in the driver's reason; a driver should name the field it
  refuses (PartBase's "does not support [...]" and driver_realsense's refusals do). A reason naming none blames all.
- Follow-ups, deliberately not in this lane: the driver Protocol keeps `settings()` / `configure()` (every driver repo
  implements them; rename = one sweep across driver_* and robot_drivers); robot_components.hardware's generated wrapper
  keeps its `settings` / `configure` port names; like_keras' console keys its unit table by "ServoSettings" /
  "CameraSettings" (tests/test_part_cli.py's `set max_effort 50Nm` is red until it also knows "ServoConfig").
- Tests: tests/test_set_config_contract.py (18, frozen before the build).
