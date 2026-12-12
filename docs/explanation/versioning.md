# Versions and compatibility

robot-components follows [Semantic Versioning 2.0.0](https://semver.org/spec/v2.0.0.html). The version lives in one
place, `pyproject.toml`'s `[project].version`; each version's changes are in the [changelog](../changelog.md).
A version says which contract you get; the commit (`uv.lock` records it) says exactly which code.

```mermaid
flowchart LR
  change([a change lands + changes/slug.type.md]) --> release[tools/release.py]
  release --> check{API + contract.json diff vs the last tag}
  check -- "a port or field removed, renamed, retyped" --> major["breaking: 1.4.2 → 2.0.0"]
  check -- "a class, port or field added" --> minor["added: 1.4.2 → 1.5.0"]
  check -- "a fix" --> patch["fixed: 1.4.2 → 1.4.3"]
  major & minor & patch --> tag[CHANGELOG section, commit Release X.Y.Z, tag vX.Y.Z]
```

## What the version protects

- **The port API** ([Port API v1](../reference/api.md)): every stock component's port names, aliases and robot_msgs
  types. `robot_components.api` is the hand-written table; `tests/test_api_v1.py` holds the classes to it.
- **The component contract**, `src/robot_components/contract.json` (shipped in the wheel, `robot_components.contract.load()`):
  every stock class's ports (`dir`, `type`, `monitor`, spelled as `deployment.describe()` spells them) and config
  fields, hashed into `contract_hash`. `tools/contract.py check` (CI) fails when it is stale;
  `tools/contract.py diff --against v1.0.0` lists what changed since a release.

| The change | Fragment | Bump |
|---|---|---|
| A port or config field removed, renamed or retyped; a class removed | `breaking` | major (while 0.x: minor) |
| A new class, port, alias or config field | `added` | minor (0.x: patch) |
| Behaviour changed, nothing renamed | `changed` | minor (0.x: patch) |
| A fix | `fixed` | patch |
| Nothing a user sees | `trivial` | none |

## Write a change, cut a release

1. With the code, add `changes/<slug>.<type>.md` (a sentence or two; a migration note for `breaking`).
   `tools/check_changes.py` (CI) fails a `src/` change without one.
2. `python tools/release.py --dry-run` shows the bump, the notes and the API / contract check;
   `python tools/release.py` sets the version, writes the CHANGELOG section, commits `Release X.Y.Z` and tags
   `vX.Y.Z`. It refuses when the contract broke and no fragment says `breaking`. `--push` pushes main and the tag.

## Pin it from another package

A range in `[project].dependencies` (the major is the compatibility line from 1.0: `robot-components>=1.1,<2`), and
the git source pinned to a release tag, never `branch = "main"`; `uv lock` records the commit:

```toml
[tool.uv.sources]
robot-components = { git = "https://github.com/zacharyyamaoka/robot_components", tag = "v1.1.0" }
```

robot_component_viz does exactly this, and stamps every layout it writes with the `contract_hash` it was drawn from.
