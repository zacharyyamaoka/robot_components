"""The registry of standard robot components (servo, cameras, conveyor, switch, can_bus) + the base to build your own.

    from robot_components import component                # any driver inside its part type's component
    servo = component(IdealServo("hinge"))                # ServoComponent, on the standard robot ports

    from robot_components import RobotComponent, PartComponent, ServoComponent, CameraComponent, ConveyorComponent

    RobotComponent(lk.Component)        every component of the robotic system, hardware or software: standard ports
      PartComponent(RobotComponent)     + a driver inside, reached only through its Protocol
        ServoComponent, ConveyorComponent, SwitchComponent, CanBusComponent, CameraComponent,
        ServoBusComponent         ONE component per CAN adapter, every servo an addressed channel (servo_bus.py)
        RgbdCameraComponent(CameraComponent), HyperspectralCameraComponent(CameraComponent)
    ServoDiagnostics, CameraDiagnostics, RgbdCameraDiagnostics, CanBusDiagnostics   each type's diagnostics spec, pure data
                                        (robot_diagnostics, re-exported by diagnostics.py with observe / diagnose;
                                        ConveyorDiagnostics, HyperspectralCameraDiagnostics, SwitchDiagnostics are
                                        diagnostics.py's own)
    transition                          the cell's status state machine, a pure function (status.py)
    component(driver)                   any driver inside its part type's component (registry.py; COMPONENT_CLASS)
    register(key, cls, config_type=)    add your own part type's component (docs/how-to/write-your-own-component.md)

Zach, 2026-12-10: "RobotComponent actually 100% needs to [live] in our domain because we get the robot_msgs and like
keras should not depend on robot_msgs!!!"; "you can have like robot_components where we wrap the driver with like
keras"; "all the components in the system wether hardware or software kinda look the same from the outside".

Runtime dependencies: robot_msgs, like_keras and robot_diagnostics (which stands on robot_msgs alone), nothing else. The driver protocols (`robot_components.driver_protocols`)
import the standard library and robot_msgs only, so a driver names them without importing like_keras — docs/peps/0002.
"""

from robot_components.camera import CameraComponent, HyperspectralCameraComponent, RgbdCameraComponent
from robot_components.can_bus import CanBusComponent
from robot_components.conveyor import ConveyorComponent
from robot_components.diagnostics import (
    CameraDiagnostics,
    CanBusDiagnostics,
    ConveyorDiagnostics,
    Diagnostics,
    HyperspectralCameraDiagnostics,
    RgbdCameraDiagnostics,
    ServoDiagnostics,
    SwitchDiagnostics,
    diagnose,
    initial_state,
    observe,
)
from robot_components.driver_protocols import (
    CameraDriver,
    CanBusDriver,
    ConveyorDriver,
    PartDriver,
    ServoBusDriver,
    ServoDriver,
    SwitchDriver,
    missing_calls,
)
from robot_components.part import PartComponent
from robot_components.registry import COMPONENT_CLASS, component, register
from robot_components.servo_bus import ServoBusComponent, ServoView, servo_bus_class
from robot_components.robot import (
    ACTUATOR_INPUTS,
    GETS,
    STANDARD_INPUTS,
    STANDARD_OUTPUTS,
    Finding,
    RobotComponent,
)
from robot_components.lifecycle_bridge import LifecycleBridge
from robot_components.ready import ReadySignal
from robot_components.servo import ServoComponent
from robot_components.switch import SwitchComponent


def __getattr__(name: str):
    """`transition` loads robot_components.status on first use. WHY lazily (like_keras A75, 2026-12-10): the status
    machine runs on python-statemachine, and the hardware tree moved here from like_keras (robot_components.hardware,
    .hardware_interface) must import without it (sim2real's venv, robotparts' sim tier, has none)."""
    if name == "transition":
        from robot_components.status import transition

        globals()["transition"] = transition
        return transition
    raise AttributeError(f"module 'robot_components' has no attribute {name!r}")


__all__ = ["ACTUATOR_INPUTS", "COMPONENT_CLASS", "component", "register", "GETS", "STANDARD_INPUTS", "STANDARD_OUTPUTS", "CameraComponent", "CameraDiagnostics",
           "CameraDriver", "CanBusComponent", "CanBusDiagnostics", "CanBusDriver", "ConveyorComponent", "ConveyorDiagnostics", "ConveyorDriver", "Diagnostics", "Finding",
           "HyperspectralCameraComponent", "HyperspectralCameraDiagnostics", "LifecycleBridge", "PartComponent", "PartDriver",
           "ReadySignal", "RgbdCameraComponent",
           "RgbdCameraDiagnostics", "RobotComponent", "ServoBusComponent", "ServoBusDriver", "ServoComponent", "ServoView", "ServoDiagnostics", "ServoDriver", "SwitchComponent", "SwitchDiagnostics", "SwitchDriver", "diagnose",
           "initial_state", "missing_calls", "observe", "servo_bus_class", "transition"]
