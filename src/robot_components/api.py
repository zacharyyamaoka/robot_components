"""The port API, version 1: every stock component's port names, their aliases, and the robot_msgs type on each port.

    from robot_components import api
    api.API_VERSION                  # "1.0.0", the same as the package's major version
    api.canonical("dx")              # "diagnostics"
    api.ports("ServoComponent")      # {"set_state": PortSpec(...), ...}
    servo.dx                         # the same port as servo.diagnostics: an alias resolves on any RobotComponent

WHY a frozen table (Zach, 2026-12-12: "finalize is the ports names (& aliases) and then the robot_msg types for the
ports. it can change thats fine ... at least we have like our first release here for a particular API, and now things
can start to build on that API version"): other packages wire to these names and decode these types, so the names and
types are the contract. `tests/test_api_v1.py` compares this table with the live classes. A change to a port's name,
direction or type fails it until this table, `API_VERSION` and the package's major version move together (PEP 0013).
Adding a new alias or a new component class is a minor change.

The table is written out by hand rather than read from the classes on purpose: it is the ruler the classes are
measured against, so a refactor that renames a port fails instead of silently changing the API.
"""
from __future__ import annotations

import dataclasses
from typing import Any

API_VERSION = "1.0.0"
"""The port API's version. Its major number is the package's major number (pyproject `version`)."""


@dataclasses.dataclass(frozen=True)
class PortSpec:
    """One port of the API: what a wiring or a decoder may rely on."""

    name: str
    direction: str  # "in" or "out"
    type: str  # a robot_msgs type path ("control/ServoState"), "bool" / "str", or "object (...)": provisional
    meaning: str

    @property
    def provisional(self) -> bool:
        """True when the port does not carry a robot_msgs message yet (its type may change in a minor release)."""
        return self.type.startswith("object")


def _in(name: str, type_: str, meaning: str) -> PortSpec:
    return PortSpec(name, "in", type_, meaning)


def _out(name: str, type_: str, meaning: str) -> PortSpec:
    return PortSpec(name, "out", type_, meaning)


# ---------------------------------------------------------------------------------------------------- the table

STANDARD: tuple[PortSpec, ...] = (
    _in("set_config", "<type's config>", "a change to the config: one message, None leaves a field alone (PEP 0006, 0012)"),
    _in("request", "interaction/CommandRequest", "a get_* or a utility call, answered on `response`"),
    _in("control", "bool", "enable (True, the default) or disable: disabled, it never commands its driver"),
    _out("current_state", "<type's state>", "what the component reads, each step"),
    _out("current_config", "<type's config>", "the config in effect, as read back"),
    _out("diagnostics", "std/DiagnosticRecord", "its health (dx), for people, ~1 Hz"),
    _out("lifecycle", "str (robot_msgs std.Lifecycle)", "like_keras A88's lifecycle word, sent when it changes"),
    _out("mode", "str (robot_msgs std.Mode)", "the state machine's box, sent when it changes"),
    _out("activity", "std/ActivityStatus", "idle / running / succeeded / failed + a dotted code, sent when it changes"),
    _out("response", "interaction/UserResponse", "the answer to a `request` or a refused set"),
    _out("log", "std/LogRecord", "its log lines"),
    _out("metrics", "std/Metrics", "the domain's metrics (PEP 0005)"),
)
"""Every RobotComponent's ports (`STANDARD_INPUTS` + `STANDARD_OUTPUTS`). `<type's ...>` is fixed per class below."""


def _typed(config: str, state: str, command: str | None = None, *extra: PortSpec) -> tuple[PortSpec, ...]:
    filled = tuple(dataclasses.replace(p, type=config if p.type == "<type's config>" else
                                       state if p.type == "<type's state>" else p.type) for p in STANDARD)
    command_port = (_in("set_state", command, "the actuator command, held until a new one arrives"),) if command else ()
    return filled + command_port + extra


_CAMERA_EXTRA = (
    _out("compressed", "sensor/CompressedImage", "the driver's own encoded frame (UVC MJPEG), once per new frame (PEP 0008)"),
    _out("camera_info", "sensor/CameraInfo", "the intrinsics"),
)

COMPONENTS: dict[str, tuple[PortSpec, ...]] = {
    "ServoComponent": _typed("control/ServoConfig", "control/ServoState", "control/ServoCommand"),
    "ServoBusComponent": _typed("control/ServoConfig", "control/ServoState", "control/ServoCommand"),
    "ConveyorComponent": _typed("object (robot_drivers ConveyorConfig; robot_msgs type not yet defined)",
                                "sensor/JointState", "control/ServoCommand"),
    "CameraComponent": _typed("sensor/CameraConfig", "sensor/Image", None, *_CAMERA_EXTRA),
    "RgbdCameraComponent": _typed("sensor/CameraConfig", "sensor/Image", None, *_CAMERA_EXTRA,
                                  _out("depth", "sensor/Image", "the depth frame, aligned to colour")),
    "HyperspectralCameraComponent": _typed(
        "sensor/CameraConfig", "object (robot_drivers hyperspectral frame; robot_msgs type not yet defined)", None,
        *_CAMERA_EXTRA),
    "SwitchComponent": _typed("control/SwitchConfig", "control/SwitchState", "control/SwitchCommand"),
    "CanBusComponent": _typed("control/CanBusConfig", "control/CanBusStatus"),
    "ServoView": (
        _in("set_config", "control/ServoConfig", "this servo's config change, batched by its bus (PEP 0011)"),
        _out("current_state", "control/ServoState", "this servo's slice of the bus state"),
        _out("current_config", "control/ServoConfig", "this servo's config, as read back"),
        _out("diagnostics", "std/DiagnosticRecord", "this servo's health"),
    ),
    "LifecycleBridge": (
        _in("lifecycle_request", "std/LifecycleRequest", "ask for a lifecycle transition (like_keras A88's verbs)"),
        _out("lifecycle_response", "interaction/UserResponse", "done | refused, the request id echoed"),
    ),
    "ReadySignal": (
        _in("local_ready", "control/SwitchState", "this cell can take material"),
        _in("downstream_ready", "control/SwitchState", "the next cell's `ready`"),
        _out("ready", "control/SwitchState", "this cell can take material now"),
    ),
    "ServedHardwareInterface": (
        _in("command", "control/ServoCommand", "the joint command (a client view over the hardware tree)"),
        _in("defines", "sensor/JointState", "joint -> position declared with the next command (homing)"),
        _out("state", "control/ServoState", "the joints' state"),
        _out("diagnostics", "std/DiagnosticRecord", "its health"),
        _out("log", "std/LogRecord", "its log lines"),
        _out("metrics", "std/Metrics", "its metrics"),
    ),
}
"""Each stock class's full port list, by class name."""

GENERATED_PART: tuple[PortSpec, ...] = (
    _out("read", "<contract's read type>", "what the part reads (alias of current_state)"),
    _in("command", "<contract's command type>", "an actuator part's command (alias of set_state); none on a sensor"),
    _out("settings", "<contract's config type>", "the config in effect (alias of current_config)"),
    _in("set_config", "<contract's config type>", "a change to the config"),
    _out("diagnostics", "std/DiagnosticRecord", "its health"),
    _in("utility_request", "interaction/CommandRequest", "a utility call (alias of request)"),
    _out("utility_response", "interaction/UserResponse", "its answer (alias of response)"),
    _out("log", "std/LogRecord", "its log lines"),
)
"""The ports robot_components.hardware generates for a part type with no stock class (a gripper, an IMU): their types
come from the part's Contract. These names are kept in v1 for the consumers that read them (io-monitor, RobotDx); each
one that differs from a RobotComponent name is listed in PORT_ALIASES."""

PORT_ALIASES: dict[str, str] = {
    "dx": "diagnostics",
    "read": "current_state",
    "settings": "current_config",
    "command": "set_state",
    "utility_request": "request",
    "utility_response": "response",
    "logs": "log",
}
"""alias -> canonical port name. A RobotComponent resolves an alias as an attribute (`servo.dx`), so wiring may use
either. WHY not `state`, `config` or `status`: those are already members of a component (its State, its Config, its
ComponentStatus), so they cannot double as port names."""

RETIRED: dict[str, str] = {
    "status": "split into lifecycle, mode and activity (PEP 0010)",
    "configure": "reserved by like_keras A88 for its lifecycle hook; the input is set_config",
}
"""Names that were ports, or look like they should be, and are not: what to use instead."""


# ---------------------------------------------------------------------------------------------------- functions

def canonical(name: str) -> str:
    """The canonical port name for `name` (itself, or what its alias points at). A retired name raises, saying what
    replaced it."""
    if name in RETIRED:
        raise KeyError(f"{name!r} is not a port in API {API_VERSION}: {RETIRED[name]}")
    return PORT_ALIASES.get(name, name)


def resolve(name: str, available) -> str | None:
    """The port among `available` that `name` means: itself, the canonical port an alias points at, or (on a generated
    part, whose names are the old ones) the alias that stands for a canonical name. None when none is there."""
    if name in available:
        return name
    target = PORT_ALIASES.get(name)
    if target is not None and target in available:
        return target
    return next((alias for alias, canon in PORT_ALIASES.items() if canon == name and alias in available), None)


def ports(class_name: str) -> dict[str, PortSpec]:
    """The API's ports of one stock class, by canonical name."""
    return {p.name: p for p in COMPONENTS[class_name]}


def type_name(port_type: Any) -> str:
    """A live port's type in the table's spelling: a robot_msgs path, `bool`, `str` or `object`."""
    if isinstance(port_type, str):
        return port_type
    name = getattr(port_type, "type_name", None)
    if isinstance(name, str):
        return name
    if callable(name):
        return name()
    return getattr(port_type, "__name__", repr(port_type))


def markdown() -> str:
    """The API as the reference page's tables (docs/reference/api.md is checked against this by a test)."""
    def rows(specs: tuple[PortSpec, ...]) -> list[str]:
        out = ["| Port | In / out | Type | Meaning |", "|---|---|---|---|"]
        for p in specs:
            kind = p.type if p.type.startswith(("<", "str", "bool", "object")) else f"`{p.type}`"
            flag = " *(provisional)*" if p.provisional else ""
            out.append(f"| `{p.name}` | {p.direction} | {kind}{flag} | {p.meaning} |")
        return out

    lines = [f"<!-- generated by robot_components.api.markdown(): API {API_VERSION}; edit api.py, not this table -->",
             "", "### Every RobotComponent", ""] + rows(STANDARD)
    for name, specs in COMPONENTS.items():
        lines += ["", f"### `{name}`", ""] + rows(specs)
    lines += ["", "### A generated part (a part type with no stock class)", ""] + rows(GENERATED_PART)
    lines += ["", "### Aliases", "", "| Alias | Canonical port |", "|---|---|"]
    lines += [f"| `{a}` | `{c}` |" for a, c in PORT_ALIASES.items()]
    lines += ["", "### Not ports", "", "| Name | Instead |", "|---|---|"]
    lines += [f"| `{n}` | {why} |" for n, why in RETIRED.items()]
    return "\n".join(lines) + "\n"


__all__ = ["API_VERSION", "COMPONENTS", "GENERATED_PART", "PORT_ALIASES", "PortSpec", "RETIRED", "STANDARD",
           "canonical", "markdown", "ports", "resolve", "type_name"]
