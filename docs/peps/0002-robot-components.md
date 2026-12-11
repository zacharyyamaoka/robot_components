---
type: decision
id: "0002"
title: "Robot components live in robot_components: RobotComponent(lk.Component) carries the standard robot ports, drivers are plain-Python Protocols"
package: robot_components
status: accepted
date: 2026-12-10
decided_by: Zach
supersedes:
superseded_by:
related: ["[[0001-adopt-the-package-standard]]", "[[Decisions/like_keras/A73|like_keras CONTRACT §15 A73]]"]
tags: [decision]
---

# 0002 · Robot components live in robot_components: RobotComponent(lk.Component) carries the standard robot ports, drivers are plain-Python Protocols

## Context

like_keras 600620e (CONTRACT §15 A71, 2026-12-10) put `ServoComponent`, `CameraComponent`, `RgbdCameraComponent`, the
`ServoDriver` / `CameraDriver` Protocols and their diagnostic rules into `like_keras/part_types.py`. That made the
domain-free component runtime carry robot part types. Zach, the same day:

> "like_keras 100% shouldn't import robot_models like keras is indepdent package"

> "so yes I want these componients and more general theya re just all like PartComponents or something.. Like all
> components I think in our robotic system basically have the same ports... like keras doesn't define thoose standard
> things its domain indepdent..."

> "The standard component that everything needs to support though is like get/set state, get/set config, out logs, dx,
> status, state, config, etc.. right so what does the standard component look like? its almost like our
> RobotComponent(lk.Component) that becomnes the base class for all the components in our robotic system?"

> "all the components in the system wether hardware or software kinda look the same from the outside"

> "I am concerned about providing back doors though.. so I think you can then basically like always hand wire it if you
> want to. but if you are just within the standard protocl than your good. ... the CameraDriver is just normal pstd
> library python you don't know abytnign about the compnetns"

and, settling where it lives:

> "yes go fully domain owned get rid of facilities"

> "RobotComponent actually 100% needs to [live] in our domain because we get the robot_msgs and like keras should not
> depend on robot_msgs!!!"

> "you can have like robot_components where we wrap the driver with like keras"

## Options

1. **Keep them in like_keras (A71).** Lost: like_keras would carry robot part types and, through `part.py`, reach into
   robot_models; Zach wants it domain-free.
2. **A `components/` folder in robot_models behind a `like-keras` extra.** Built on a lane (robot_models
   `lane/part-components`) and dropped: robot_models is the models layer (numpy + robot_msgs); a like_keras-aware
   folder there mixes the runtime into the models, and every robot_models user would see an optional import path.
3. **A new thin package `robot_components` (robot_msgs + like_keras only).** Chosen.

## Decision

- `src/robot_components/robot.py` (`RobotComponent(lk.Component)`): the base of every component of the robotic system,
  hardware or software (planner, controller, BT skill). Standard ports: in `set_config`, `request`; out
  `current_state`, `current_config`, `diagnostics` (DiagnosticRecord), `status` (std.MODES), `response`. Gets and
  utilities share the one `request` / `response` pair, so a new verb is never a new port.
- lk's `health` facility is set from `diagnostics` in one place (`RobotComponent._diagnose`), so a system-wide health
  walk never reads a failing part as ok (`test_a_system_health_walk_never_reads_a_failing_part_as_ok`).
- `src/robot_components/part.py` (`PartComponent(RobotComponent)`) adds only the driver: checked at activate against its
  Protocol, and RobotComponent's hooks bound to the Protocol's calls. `ServoComponent` (adds `set_state`),
  `CameraComponent`, `RgbdCameraComponent` (adds `depth`) subclass it.
- `src/robot_components/driver_protocols.py`: `PartDriver`, `ServoDriver`, `CameraDriver` as `typing.Protocol`s that
  import only the standard library and robot_msgs. No optional calls and no `getattr` fallbacks: a component that
  needs more than the protocol is one you hand-write.
- like_keras deletes `part_types.py` (CONTRACT §15 A73 supersedes A71) and imports neither robot_msgs-domain
  components nor drivers. robot_models gets nothing from this change.

## Consequences

- `RobotComponent` still subclasses today's `lk.Component`, which declares `log`, `health` and `metrics`. like_keras's
  A75 (a later lane) removes those facilities from the bare Component; RobotComponent then declares them itself under
  robotics names (`diagnostics` / dx). Until then `health` mirrors `diagnostics`.
- The driver repos (driver_moteus, driver_realsense, driver_obsbot) conform to a protocol here by having its calls,
  never by import; their examples still use `like_keras.part.part_component` until A75 moves that too.
- Tests: `tests/test_part_components.py` (every RobotComponent subclass exposes the same standard ports; health
  follows diagnostics; conformance through the component; drivers swap in a running system) and
  `tests/test_import_direction.py` (the package imports robot_msgs + like_keras only; the protocols import no
  like_keras; both checks held red on planted violations).
- Report: `reports/part-components-2026-12-10.html`.

## Amendments

- **2026-12-10:** "robot_msgs + like_keras only" now also allows robot-diagnostics, which itself depends on robot_msgs alone: each part type's diagnostics spec, `observe` and `diagnose` run inside the component (Zach, Daily Note 2026-12-10: "lets have these live inside of the component"; `robot_components.diagnostics` re-exports them).
- **2026-12-11:** the "driver -> its part type's component" wrapping moved here from robot_drivers. `robot_components.component(driver, contract=None, **options)` and its table `COMPONENT_CLASS` live in `src/robot_components/registry.py`; `robot_drivers.component` is a deprecated shim over it. Zach: "robot component almost has like the registry of robot components that you can add to the system ... everything else is just really kind of like pure functional standard library. And then we only add the asynchronous stuff ... right at the end". So robot_drivers and every driver_* package are plain Python, and robot_components is the only layer that knows like_keras. Dispatch keeps robot_drivers' `contract_of` rule (settings type + a camera's / switch's `kind`; the Protocols cannot tell a servo from a conveyor or a gripper, all three answer the same calls): robot_msgs settings types map to their key directly; any other settings type finds the Contract declared beside it in its already-loaded module, never by importing robot_drivers. Test: `tests/test_registry.py` (every robot_drivers outside lands where it did before).
