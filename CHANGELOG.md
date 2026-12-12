# Changelog

What changed in robot-components, version by version, newest first. Pending changes are files in
`changes/` (how to write one: `changes/README.md`); `tools/release.py` turns them into the next section.

<!-- towncrier release notes start -->

## 1.1.0 — 2026-12-12

### Added

- `robot_components.contract` and the committed `contract.json` (shipped beside it): every stock component class's ports
  (direction, type, monitor, spelled as `deployment.describe()` spells them) and config fields, with a `contract_hash`.
  `tools/contract.py write|check|diff --against <ref>` keeps it current (CI runs `check`) and calls a removed, renamed or
  retyped port or field breaking. robot_component_viz stamps each layout with the hash, so it can say which layouts a
  new robot_components moved.


## 1.0.0 — 2026-12-12

- First versioned release: port API v1 (PEP 0013) freezes every stock component's port names, aliases and robot_msgs
  types. Earlier history is in git.
