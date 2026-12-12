# Registry

`component(driver)` puts any driver inside its part type's like_keras component. The table below is
`registry.COMPONENT_CLASS`; a type not in it goes in the generated wrapper (`robot_components.hardware.part_component`),
and `register` adds your own ([Write your own component](../how-to/write-your-own-component.md)).

| part type (contract key) | component | driver Protocol (`driver_protocols.PROTOCOLS`) | recognised by |
|---|---|---|---|
| `servo` | `ServoComponent` | `ServoDriver` | robot_msgs `ServoSettings` |
| `camera/rgb` | `CameraComponent` | `CameraDriver` | robot_msgs `CameraSettings` + `kind = "rgb"` |
| `camera/rgbd` | `RgbdCameraComponent` | `CameraDriver` | robot_msgs `CameraSettings` + `kind = "rgbd"` |
| `camera/hyperspectral` | `HyperspectralCameraComponent` | `CameraDriver` | robot_msgs `CameraSettings` + `kind = "hyperspectral"` |
| `conveyor` | `ConveyorComponent` | `ConveyorDriver` | the Contract declared beside robot_drivers' `ConveyorSettings` |
| `switch/light` | `SwitchComponent` | `SwitchDriver` | robot_msgs `SwitchSettings` + `kind = "light"` |
| `can_bus` | `CanBusComponent` | `CanBusDriver` | robot_msgs `CanBusSettings` |
| any other (gripper, encoder, compute, ...) | `hardware.ContractPart` (generated) | `PartDriver` | the Contract declared beside its settings type |

Why the settings type and not the Protocol alone: a servo, a conveyor and a gripper answer the same calls; what tells
them apart is the settings type a driver returns (and a camera's or switch's `kind`), the rule robot_drivers'
`contract_of` always used ([PEP 0002](../peps/0002-robot-components.md), amendment 2026-12-11).

::: robot_components.registry

::: robot_components.driver_protocols
