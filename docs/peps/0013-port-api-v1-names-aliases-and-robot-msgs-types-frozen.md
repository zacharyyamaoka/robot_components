---
type: decision
id: "0013"
title: "Port API v1: the port names, their aliases and the robot_msgs types are frozen as robot_components 1.0.0"
package: robot_components
status: accepted
date: 2026-12-12
decided_by: Zach
supersedes:
superseded_by:
related: ["[[0010-lifecycle-mode-activity-and-dx-each-get-their-own-port]]", "[[0011-one-servobuscomponent-per-can-adapter-servos-as-addressed]]", "[[0012-the-set-config-port-judges-with-like-keras-the-driver-applies]]"]
tags: [decision]
---
# 0013 · Port API v1: the port names, their aliases and the robot_msgs types are frozen as robot_components 1.0.0

## Context

Zach, 2026-12-12: "we kinda want to try to achieve a stable robot components thing. The whole point here what we need
to basically just finalize is the ports names (& aliases) and then the robot_msg types for the ports. it can change
thats fine ... at least we have like our first release here for a particular API, and now things can start to build on
that API version."

Ports had changed names three times in two days (`status` split into three, `configure` reserved by like_keras A88,
the bus and its views added), so consumers had no fixed point to build on.

## Options

- **Freeze what the classes declare today, with a hand-written table checked against them. Chosen.** It releases
  now, and a rename fails a test instead of slipping through.
- **Rename to one scheme first** (the generated part's `read` / `command` / `settings` / `utility_*` to the
  RobotComponent names). It would break io-monitor and RobotDx, which read the generated names, in the same release.
  Aliases give the one scheme without the break.
- **Derive the table from the classes.** No ruler: a refactor would change the API without anyone noticing.

## Decision

- `robot_components.api` holds the table: `STANDARD` (every RobotComponent), `COMPONENTS` (each stock class's full port
  list, with robot_msgs types), `GENERATED_PART`, `PORT_ALIASES`, `RETIRED`, and `API_VERSION = "1.0.0"`.
- **Aliases resolve as attributes, in both directions.** `servo.dx` is `servo.diagnostics`, and on a generated
  part `part.current_state` is `part.read`. The aliases are `dx`, `read`, `settings`, `command`, `utility_request`,
  `utility_response` and `logs`. `state`, `config` and `status` cannot be aliases, because they are already members of
  a component.
- **Three ports are provisional:** the conveyor's config and the hyperspectral camera's frame are robot_drivers
  dataclasses, typed `object`. Their robot_msgs types can land in a minor release.
- **Versioning.** The package's major version is the API's major version. A changed name, direction or type is a
  major. A new alias, port or class is a minor. `tests/test_api_v1.py` enforces it: the live classes must equal the
  table, the reference page must be the generated table, and the majors must agree.
- Package version 0.1.0 → **1.0.0**, tagged `v1.0.0`.

## Consequences

- Downstream packages pin `robot-components>=1,<2` and wire by the names in `docs/reference/api.md`.
- A port rename now costs a major version and a PEP, which is the point. The open port proposals (request/response by
  id, device identity at connect) land as additions where they can.
