"""The robotic system's like_keras components, on one set of standard robot ports.

    from robot_components import RobotComponent, PartComponent, ServoComponent, CameraComponent

    RobotComponent(lk.Component)        every component of the robotic system, hardware or software: standard ports
      PartComponent(RobotComponent)     + a driver inside, reached only through its Protocol
        ServoComponent, CameraComponent, RgbdCameraComponent(CameraComponent)
    ServoDiagnostics, CameraDiagnostics, RgbdCameraDiagnostics   each type's diagnostics spec, pure data
                                        (robot_diagnostics, re-exported by diagnostics.py with observe / diagnose)
    transition                          the cell's status state machine, a pure function (status.py)

Zach, 2026-12-10: "RobotComponent actually 100% needs to [live] in our domain because we get the robot_msgs and like
keras should not depend on robot_msgs!!!"; "you can have like robot_components where we wrap the driver with like
keras"; "all the components in the system wether hardware or software kinda look the same from the outside".

Runtime dependencies: robot_msgs, like_keras and robot_diagnostics (which stands on robot_msgs alone), nothing else. The driver protocols (`robot_components.driver_protocols`)
import the standard library and robot_msgs only, so a driver names them without importing like_keras — docs/peps/0002.
"""

from typing import TYPE_CHECKING

# WHY lazy (PEP 562; like_keras A75, 2026-12-10): robot_components.hardware and .hardware_interface, moved here from
# like_keras, need robot_msgs and like_keras only. Importing them runs this file, and the eager imports here pulled in the
# cell's state machine (python-statemachine) and robot_diagnostics, so a part tree in sim2real's venv failed to import.
# `from robot_components import ServoComponent` works exactly as before; each name loads its module on first use.
_WHERE = {
    "CameraComponent": "camera", "RgbdCameraComponent": "camera",
    "CameraDiagnostics": "diagnostics", "Diagnostics": "diagnostics", "RgbdCameraDiagnostics": "diagnostics",
    "ServoDiagnostics": "diagnostics", "diagnose": "diagnostics", "initial_state": "diagnostics",
    "observe": "diagnostics",
    "CameraDriver": "driver_protocols", "PartDriver": "driver_protocols", "ServoDriver": "driver_protocols",
    "missing_calls": "driver_protocols",
    "PartComponent": "part",
    "ACTUATOR_INPUTS": "robot", "GETS": "robot", "STANDARD_INPUTS": "robot", "STANDARD_OUTPUTS": "robot",
    "Finding": "robot", "RobotComponent": "robot",
    "ServoComponent": "servo",
    "transition": "status",
}


def __getattr__(name: str):
    module = _WHERE.get(name)
    if module is None:
        raise AttributeError(f"module 'robot_components' has no attribute {name!r}")
    import importlib

    value = getattr(importlib.import_module(f"robot_components.{module}"), name)
    globals()[name] = value
    return value


def __dir__() -> list[str]:
    return sorted([*globals(), *_WHERE])


if TYPE_CHECKING:  # for type checkers and IDEs: the same names, eagerly
    from robot_components.camera import CameraComponent, RgbdCameraComponent
    from robot_components.diagnostics import (
        CameraDiagnostics,
        Diagnostics,
        RgbdCameraDiagnostics,
        ServoDiagnostics,
        diagnose,
        initial_state,
        observe,
    )
    from robot_components.driver_protocols import CameraDriver, PartDriver, ServoDriver, missing_calls
    from robot_components.part import PartComponent
    from robot_components.robot import (
        ACTUATOR_INPUTS,
        GETS,
        STANDARD_INPUTS,
        STANDARD_OUTPUTS,
        Finding,
        RobotComponent,
    )
    from robot_components.servo import ServoComponent
    from robot_components.status import transition

__all__ = ["ACTUATOR_INPUTS", "GETS", "STANDARD_INPUTS", "STANDARD_OUTPUTS", "CameraComponent", "CameraDiagnostics",
           "CameraDriver", "Diagnostics", "Finding", "PartComponent", "PartDriver", "RgbdCameraComponent",
           "RgbdCameraDiagnostics", "RobotComponent", "ServoComponent", "ServoDiagnostics", "ServoDriver", "diagnose",
           "initial_state", "missing_calls", "observe", "transition"]
