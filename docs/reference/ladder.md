# Component ladder

A driver's own ladder (robot_drivers, D0 vendor only → D3 protocol) ends at the Protocol. Whether it works as a
component of the system is judged here, per component type:

| level | what | oracle | ruler |
|---|---|---|---|
| C0 | wraps: `component(driver)` gives the type's component; a driver missing a Protocol call is refused, naming it | `driver_protocols.PROTOCOLS` + `registry.COMPONENT_CLASS` | `test_c0_wraps` |
| C1 | ports: current_state / current_config / diagnostics (ok) after an update; set_config read back; a dry-run utility answered on `response`; an actuator's set_state takes effect | the component's own ports | `test_c1_ports` |
| C2 | RobotDx: io-monitor's component subscriber reads it through its exposed like_keras ports, every field of the type's page fills, and a utility called through like_keras on `request` answers | RobotDx's own code | `test_c2_robotdx` (skipped only where io-monitor is not on this machine) |

```python
from robot_drivers import SERVO, IdealServo
from robot_components.ladder import ComponentCase, ComponentRulers

class TestMyServo(ComponentRulers):          # pytest collects test_c0_wraps, test_c1_ports, test_c2_robotdx
    case = ComponentCase("my servo", lambda: IdealServo("hinge"), SERVO)
```

Where every stock type stands today (`tests/test_component_ladder.py`, 2026-12-11):

| component | C0 | C1 | C2 |
|---|---|---|---|
| servo, camera rgb, camera rgbd, switch, can_bus | pass | pass | pass |
| conveyor | pass | pass | expected fail: `current_config` (robot_drivers' ConveyorSettings) is an `object` port, which does not cross like_keras' wire |
| camera hyperspectral | pass | pass | expected fail: `current_state` (robot_drivers' SpectralFrame) is an `object` port, same reason |
| gripper (generated wrapper) | pass | pass | skip: no typed component, so RobotDx has no way to it |

::: robot_components.ladder
