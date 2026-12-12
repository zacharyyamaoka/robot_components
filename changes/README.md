# changes/

One file per change, written when the change lands: `changes/<slug>.<type>.md`, a sentence or two for someone who uses
this package (a Zach quote and a WHY are welcome). `tools/release.py` turns the pending files into the next
`## X.Y.Z` section of [CHANGELOG.md](../CHANGELOG.md), picks the bump from their types, and removes them.

| type | CHANGELOG section | bump from 1.0 on | bump while 0.x |
|---|---|---|---|
| `breaking` | Breaking (add a migration note) | major | minor |
| `added` | Added | minor | patch |
| `changed` | Changed | minor | patch |
| `deprecated` | Deprecated | minor | patch |
| `fixed` | Fixed | patch | patch |
| `trivial` | not shown | none | none |

Removing or renaming a public name, a port or a config field is `breaking`. `tools/check_changes.py` (CI) fails a
change to `src/` that has no fragment. The convention: [docs/explanation/versioning.md](../docs/explanation/versioning.md).
