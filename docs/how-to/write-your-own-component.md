# Write your own component

**Goal:** a part type robot_components has no class for yet (here a dial: one angle, read-only) on the standard robot
ports, built by `component(driver)` like every stock type, without editing this package.

```mermaid
flowchart LR
  driver["Dial<br/>plain Python driver<br/>(stdlib + robot_msgs)"] --> protocol["DialDriver<br/>typing.Protocol"]
  protocol --> comp["DialComponent(PartComponent)<br/>standard robot ports"]
  comp --> registry["register('dial', DialComponent)<br/>component(driver) finds it"]
```

Zach, 2026-12-11: "if you want to extend it, you should just ... import the base component and then you can implement
it yourself". Three steps, each its own layer:

1. **The driver** is plain Python: the calls of `PartDriver` plus its own `read()`. It imports no like_keras and no
   robot_components.
2. **The component** subclasses `PartComponent`: it names the driver's `protocol`, types `current_state`, and writes
   `observe` (one read -> its outputs). Diagnostics, status, `set_config` / `current_config`, the `request` /
   `response` utilities and `control` come from the base.
3. **Register it** (`register(key, cls, settings_type=...)`) so `component(driver)` finds it by the driver's settings
   type, or skip registering and hand-wire `DialComponent(driver=...)` yourself. Both give the same component.

```python
import dataclasses
from typing import Protocol, runtime_checkable

import numpy as np
from like_keras.component import Out
from robot_msgs.sensor import JointState

from robot_components import PartComponent, component, register
from robot_components.driver_protocols import PartDriver, missing_calls


# 1. the driver: plain Python
@dataclasses.dataclass(frozen=True)
class DialSettings:
    gain: float | None = None  # None = leave it (a configure names only what changes)


class Dial:
    def __init__(self, name: str = "dial") -> None:
        self.name, self._settings, self._turns = name, DialSettings(gain=1.0), 0

    def status(self) -> str:
        return "operational"

    def settings(self) -> DialSettings:
        return self._settings

    def configure(self, changes: DialSettings) -> DialSettings:
        if changes.gain is None:
            raise ValueError("configure names nothing to change")
        self._settings = dataclasses.replace(self._settings, gain=changes.gain)
        return self._settings

    def utilities(self) -> tuple:
        return ()

    def run(self, name: str, *, dry_run: bool = False):
        raise KeyError(f"{self.name!r} offers no utility {name!r}")

    def read(self) -> JointState:
        self._turns += 1
        return JointState(name=(self.name,), position=np.array([0.01 * self._turns * self._settings.gain]))


# 2. the component: the base does the rest
@runtime_checkable
class DialDriver(PartDriver, Protocol):
    def read(self) -> JointState: ...


class DialComponent(PartComponent):
    protocol = DialDriver
    current_state = Out("sensor/JointState")

    def observe(self, reading, inputs, publish, *, changed):
        self.state.reading = reading
        if reading is not None:
            self.state.current_state = reading
        return {"current_state": reading}


# 3. register it: component(driver) now finds it by the driver's settings type
register("dial", DialComponent, settings_type=DialSettings)

print(missing_calls(Dial(), DialDriver))           # () : the driver conforms
dial = component(Dial())
out = dial.update()
print(type(dial).__name__, out.current_state.position, out.diagnostics.level)
out = dial.update(set_config=DialSettings(gain=2.0))
print(out.current_config)

same = DialComponent(driver=Dial())                 # hand-wired: the same class, no registry involved
print(type(same).__name__, same.update().current_state.name)
```

Output:

```text
()
DialComponent [0.01] ok
DialSettings(gain=2.0)
DialComponent ('dial',)
```

**Prove it like the stock types.** Climb it on the component ladder (`robot_components.ladder`, C0 wraps, C1 ports,
C2 RobotDx) by giving a `ComponentCase` to a `ComponentRulers` subclass in your tests. C2 needs RobotDx to have a page
for the part type and every port typed with a robot_msgs message (an `object` port does not cross like_keras' wire).

**When it belongs here instead:** a part type every robot will have (a gripper, an encoder) gets its class in this
package and a row in `registry.COMPONENT_CLASS`, with its Protocol in `driver_protocols.PROTOCOLS`.
