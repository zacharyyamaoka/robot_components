`robot_components.contract` and the committed `contract.json` (shipped beside it): every stock component class's ports
(direction, type, monitor, spelled as `deployment.describe()` spells them) and config fields, with a `contract_hash`.
`tools/contract.py write|check|diff --against <ref>` keeps it current (CI runs `check`) and calls a removed, renamed or
retyped port or field breaking. robot_component_viz stamps each layout with the hash, so it can say which layouts a
new robot_components moved.
