# System

A driver (plain Python, no like_keras) sits inside a part component; the component puts it on the standard robot ports
that every robot component, hardware or software, shares.

<!-- --8<-- [start:diagram] -->
```mermaid
flowchart LR
  subgraph lk[like_keras: domain-free runtime]
    Component[lk.Component]
  end
  subgraph rc[robot_components]
    Robot[RobotComponent<br/>standard robot ports]
    Part[PartComponent<br/>+ a driver]
    Servo[ServoComponent<br/>+ set_state]
    Camera[CameraComponent]
    Rgbd[RgbdCameraComponent<br/>+ depth]
    Hsi[HyperspectralCameraComponent<br/>cube on current_state]
    Conveyor[ConveyorComponent<br/>+ set_state]
    Switch[SwitchComponent<br/>+ set_state]
    CanBus[CanBusComponent<br/>read-only]
    Protocols[[driver_protocols<br/>ServoDriver, ConveyorDriver, SwitchDriver, CanBusDriver, CameraDriver<br/>stdlib + robot_msgs]]
  end
  Component --> Robot --> Part --> Servo
  Part --> Conveyor
  Part --> Switch
  Part --> CanBus
  Part --> Camera --> Rgbd
  Camera --> Hsi
  Robot --> Software[planner, controller, skill]
  Servo -. calls only .-> Protocols
  Camera -. calls only .-> Protocols
  Conveyor -. calls only .-> Protocols
  Switch -. calls only .-> Protocols
  CanBus -. calls only .-> Protocols
  Drivers[(driver_moteus, driver_realsense, driver_obsbot,<br/>driver_hikrobot, driver_chnspec,<br/>driver_iot_relay, robot_drivers' Ideal drivers)] -. conform to .-> Protocols
  msgs[(robot_msgs: port types)] -.-> rc
```
<!-- --8<-- [end:diagram] -->

## The parts

| Part | Job | Code |
|---|---|---|
| RobotComponent | the standard robot ports; health follows diagnostics; gets and utilities over request/response | `src/robot_components/robot.py` |
| PartComponent | a driver inside, checked against its Protocol at activate, reached only through it | `src/robot_components/part.py` |
| ServoComponent | a servo: `set_state` (ServoCommand) in, ServoState out, `ServoDiagnostics` | `src/robot_components/servo.py` |
| ConveyorComponent | a conveyor belt: `set_state` (ServoCommand, velocity mode) in, JointState (m, m/s) out, `ConveyorDiagnostics` | `src/robot_components/conveyor.py` |
| SwitchComponent | a relay-switched load (a light): `set_state` (SwitchCommand) in, SwitchState out, SwitchConfig (watchdog) on the config ports, the last command re-sent as keep-alive, `SwitchDiagnostics` | `src/robot_components/switch.py` |
| CanBusComponent | a CAN / CAN-FD adapter's bus (an fdcanusb), read-only: CanBusStatus out, CanBusConfig on the config ports, robot_diagnostics' `CanBusDiagnostics` (bus state; TEC / REC as readings) | `src/robot_components/can_bus.py` |
| CameraComponent, RgbdCameraComponent, HyperspectralCameraComponent | a camera: Image out (+ depth) or a spectral cube, CameraInfo, `CameraDiagnostics` / `RgbdCameraDiagnostics` / `HyperspectralCameraDiagnostics` | `src/robot_components/camera.py` |
| Diagnostics specs | robot_diagnostics' per-type specs and `observe` / `diagnose`, re-exported; the ~1 Hz cadence (`dx_due`) | `src/robot_components/diagnostics.py` |
| Status state machine | `transition`: error, diagnostics, control, driver status → std.MODES ([the cell](cell.md)) | `src/robot_components/status.py` (re-exports robot_state_machine.standard) |
| Driver protocols | what a component needs from a driver; imports no like_keras | `src/robot_components/driver_protocols.py` |
