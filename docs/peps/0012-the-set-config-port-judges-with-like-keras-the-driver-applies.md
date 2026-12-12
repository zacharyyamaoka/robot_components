---
type: decision
id: "0012"
title: "The set_config port judges a change with like_keras's judge and answers with its ConfigUpdate; the driver, not like_keras's set_config, applies it"
package: robot_components
status: accepted
date: 2026-12-12
decided_by: dispatcher
supersedes:
superseded_by:
related: ["[[0006-set-config-is-one-message-with-none-leave]]", "[[0002-robot-components]]"]
tags: [decision]
---

# 0012 · The set_config port judges a change with like_keras's judge and answers with its ConfigUpdate; the driver, not like_keras's set_config, applies it

## Context

From PEP 0006 on, `RobotComponent._set_config` carried its own engine: per-field rows, the atomic rule, dry run, the
generation. like_keras A80 (2026-12-11) has the same mechanism for a component's construction Config
(`like_keras.system.set_config`). Two engines for one mechanism drift. Zach, 2026-12-12:

> "the mechanisms itself we can kinda like get working in like keras and then in robot components, each component
> should be tested to make sure like their config stuff works"

So the ask: route the port through like_keras's engine if that maps cleanly without editing the frozen
`tests/test_set_config_contract.py`, and say exactly why where it does not.

## Decision

**What is like_keras's now (one copy, in like_keras):**

- **The judge.** The port's field-by-field verdict is `like_keras.config.check_fields` (unknown, unchanged, wrong plain
  type, the component's own `field_problem`, fixed), the same function `like_keras.system.set_config` judges with
  (like_keras A97 made it public).
- **The atomic rule.** `like_keras.config.all_or_none`, both before the driver is called and after it refuses.
- **The words and the answer.** `TIERS` and `OUTCOMES` are like_keras's; every set_config leaves a
  `like_keras.config.ConfigUpdate` (`RobotComponent.last_config_update`) and `response` is said from it.
- **The generation rule.** `like_keras.config.changed_fields`: a set that applied or restarted any field counts one.
- **The proof.** Every registry component passes `like_keras.testing.ConfigConformance` on its sim driver
  (`tests/test_config_conformance.py`); the Configs now mark their tiers (`dx_period_s`, `utilities`, `dx`,
  `not_heard_after` live; a generated part wrapper's identity and port types fixed).

**What stays here, and why it cannot be `like_keras.system.set_config(self, ...)`:**

1. **Different object.** The port carries the *driver's* config (a robot_msgs `CameraConfig`, `ServoConfig`, ...;
   None = leave as is) read back from the device. `like_keras.system.set_config` changes the component's own frozen
   construction Config (`self.config`: its dx thresholds, never the driver's settings). They are two configs with two
   owners; routing one into the other would make the device's exposure a field of the component's datasheet.
2. **The device validates, not a dataclass.** like_keras validates with `dataclasses.replace` (the Config's own
   `__post_init__`). A driver config is valid when the device takes it: 30 dB of gain is refused by the sensor
   (`configure()` raising), which no dataclass knows. So applying stays `apply_config` (the driver's `configure`),
   and a driver refusal is mapped back into rows with the same atomic rule.
3. **Restart means a different thing.** At the port, `restart` is "the driver restarts its own stream" (librealsense
   `rs.config`, V4L2 `S_FMT`), done inside `configure`. like_keras's restart is deactivate + activate of the whole
   component under its group lock, which for a part would also drop its dx state's timers and its status machine's
   step for nothing.
4. **Same step, landed.** The port answers in the step the message arrived, with the device's read back.
   `like_keras.system.set_config` asked from inside a step lands only after it (`landed` False), so `current_config`
   and `response` would say the old config for a step.
5. **A dry run is per field.** The frozen contract asks a default-atomic dry run to answer each field on its own
   (`exposure_time` applied beside a refused fixed `color_enabled`: "which of these may I set?"); like_keras's atomic
   dry run refuses all. The port therefore skips the atomic rule on a dry run (`check_fields` rows as they are).
6. **A software component's port stays opt-in.** RobotComponent's lk Config fields are now marked live, so
   `like_keras.system.set_config(planner, {"dx_period_s": 2.0})` applies; but the frozen contract keeps a plain
   software component's *port* refusing (`test_a_software_component_answers_set_config_with_a_refusal`): the port
   reaches `apply_config`, which a component overrides to take port config.

## Alternatives that lost

- **Forward the port to `like_keras.system.set_config(self, ...)`.** Refused by 1-6 above; it would also turn the
  frozen dry-run and software-refusal tests red.
- **Keep the private engine.** Two copies of the same rules; the next change to A80's judge would not reach the port.

## Consequences

- One judge, one vocabulary, one answer type for every config path; the port's response and `last_config_update` say
  the same thing (tested).
- Two behaviour changes, both to A80's rule: the same value again is `unchanged` even for a fixed field (it was
  refused), and under the atomic rule a field already in effect beside a refused one is answered refused ("atomic:
  X refused, so nothing was applied"), not unchanged. The frozen contract is green on both.
- A supported field a driver leaves out of its declared tiers is judged by its default tier, as before.
- Still open: the kit checks a component's *construction* Config; the device config the port carries is checked by
  the frozen contract on a fake RGBD driver and by each driver repo's own kit run (docs/how-to/prove-a-driver-s-config.md).

## Undo

`git revert` the commit that routed `_set_config` through `like_keras.config` (robot_components main), or restore
`_set_config` from its parent; like_keras keeps `check_fields` either way (its own set_config uses it).
