# robot-components

<!-- WHY a hero (Zach, 2026-12-10: "a hero video/image/diagram on each home page that really at a glance tells you what
you want to see"). Default: the system diagram. Replace with a short video or image of the real thing when there is
one: <figure class="hero" markdown>![what it shows](assets/hero.png)<figcaption>…</figcaption></figure>
(assets/hero.png is the README's hero: the first gallery example's first figure, refreshed on every docs build). -->
<div class="hero" markdown>

--8<-- "docs/explanation/system.md:diagram"

</div>

--8<-- "README.md:overview"

The registry of standard robot components (servo, cameras, conveyor, switch, can_bus) + the base to build your own: component(driver) puts any driver inside its part type's like_keras component on one set of standard robot ports; RobotComponent and PartComponent are the base you subclass for a new one. Driver protocols are plain Python (stdlib + robot_msgs), so a driver never imports like_keras; the component ladder (C0 wraps, C1 ports, C2 RobotDx) proves each type.

## Quick start

--8<-- "README.md:quickstart"

**Extend it:** subclass `PartComponent` (or `RobotComponent` for software), then `register("my_type", MyComponent,
config_type=MyConfig)` or hand-wire `MyComponent(driver=...)` —
[Write your own component](how-to/write-your-own-component.md).

## Scope

--8<-- "docs/explanation/scope.md:scope"

[More on scope](explanation/scope.md) · [the contract](explanation/contract.md)

## Built on

--8<-- "README.md:built-on"

## Used by

--8<-- "README.md:used-by"

## Where to go next

<!-- WHY here, not in the README (Zach, 2026-12-11: "really slim it down... most of the stuff should be in the
documentation"): the docs map is for someone already on the docs site. -->
| | |
|---|---|
| [Tutorial](tutorial/index.md) | learn it by doing, simple → complex (the [gallery](gallery/index.md), in order) |
| [How-to](how-to/index.md) | recipes for one goal each |
| [Reference](reference/index.md) | the API, generated from the code |
| [Explanation](explanation/index.md) | why: the [scope](explanation/scope.md), the [contract](explanation/contract.md), the [decisions](peps/index.md) |
