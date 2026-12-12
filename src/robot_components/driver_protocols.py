"""What a part component needs from a driver: one `typing.Protocol` per part type, plain Python.

    from robot_components.driver_protocols import ServoDriver, CameraDriver, missing_calls

    isinstance(MoteusServoPart(...), ServoDriver)        # True: a driver conforms by having the calls, never by import
    missing_calls(my_driver, ServoDriver)                # () when it conforms, else the names it lacks

A driver is ordinary Python: it knows nothing about components, ports or like_keras. A part component
(`robot_components.PartComponent`) holds one driver and reaches it ONLY through the calls named here.

Zach, 2026-12-10: "the CameraDriver is just normal pstd library python you don't know abytnign about the compnetns";
"I am concerned about providing back doors though.. so I think you can then basically like always hand wire it if you
want to. but if you are just within the standard protocl than your good."

So:
- **The protocol is the part outside (PEP 0005) minus `diagnostics()`**: the component computes diagnostics from the
  driver's state. Every other call a component makes is here, `status()`, `utilities()` and `run()` included.
  WHY no optional calls (the like_keras version used `getattr(driver, "run", None)`): an optional call read through
  `getattr` is a back door, a component that behaves differently depending on what a driver happens to have. A driver
  without a utility returns `()` from `utilities()`; a component that needs more than this protocol is a component
  you write yourself (hand wiring), not a hidden lookup in this one.
- **Stdlib + robot_msgs only.** This module imports no like_keras and no numpy, so a
  driver package can name these protocols (in its tests, its types) without pulling in the component layer.
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Any, Protocol, runtime_checkable

if TYPE_CHECKING:  # annotations only: the protocols are checked by their call names
    from robot_msgs.control import (CanBusConfig, CanBusStatus, ServoCommand, ServoConfig, ServoState, SwitchCommand,
                                    SwitchConfig, SwitchState)
    from robot_msgs.sensor import CameraInfo, CameraConfig, Image, JointState, RgbdFrame


@runtime_checkable
class PartDriver(Protocol):
    """The calls every part type's driver answers (robot_models' part outside, PEP 0005, minus `diagnostics()` and
    `close()`).

    - `name`: the part's name (a servo's joint, a camera's frame);
    - `status()`: robot_msgs `std.MODES` (initialization, operational, maintenance, software_update, offline);
    - `settings()` / `configure(changes)`: the type's settings as they read back; a refusal raises ValueError/TypeError;
    - `utilities()` / `run(name, dry_run=...)`: the part's named utilities (robot_models `Utility` / `UtilityResult`);
      an unknown name raises KeyError.
    """

    name: str

    def status(self) -> str: ...

    def settings(self) -> Any: ...

    def configure(self, changes: Any) -> Any: ...

    def utilities(self) -> tuple[Any, ...]: ...

    def run(self, name: str, *, dry_run: bool = False) -> Any: ...


@runtime_checkable
class ServoDriver(PartDriver, Protocol):
    """A servo's driver: `read()` -> ServoState naming `(name,)`, `command(ServoCommand)` naming the same joint."""

    def read(self) -> ServoState: ...

    def command(self, command: ServoCommand) -> None: ...

    def settings(self) -> ServoConfig: ...

    def configure(self, changes: ServoConfig) -> ServoConfig: ...


@runtime_checkable
class CameraDriver(PartDriver, Protocol):
    """A camera's driver: `kind` ("rgb" | "rgbd" | "hyperspectral"), `read()` -> Image (rgb), RgbdFrame (rgbd) or a
    spectral cube (hyperspectral: robot_drivers' SpectralFrame, `data` (lines, pixels, bands) + `wavelengths` + `header`;
    robot_msgs has no message for one yet), and `camera_info()` -> the optics."""

    kind: str

    def read(self) -> Image | RgbdFrame | Any: ...

    def camera_info(self) -> CameraInfo: ...

    def settings(self) -> CameraConfig: ...

    def configure(self, changes: CameraConfig) -> CameraConfig: ...


@runtime_checkable
class ConveyorDriver(PartDriver, Protocol):
    """A conveyor's driver (robot_drivers' CONVEYOR outside): `read()` -> JointState naming `(name,)` (position = belt travel
    m, velocity = speed m/s), `command(ServoCommand)` a belt speed (velocity mode: a NaN position; `mode=("stop",)` stops
    it). Its settings are robot_drivers' ConveyorConfig (max_speed, acceleration), not a robot_msgs type.

    WHY a ServoCommand (robot_drivers conveyor.py): robot_msgs has no belt command, and ServoCommand already takes "rad or
    m" and a NaN position ("no position target", moteus velocity mode)."""

    def read(self) -> JointState: ...

    def command(self, command: ServoCommand) -> None: ...


@runtime_checkable
class SwitchDriver(PartDriver, Protocol):
    """A switch's driver (robot_drivers' switch outside, SWITCH_LIGHT; its PEP 0003): `kind` ("light"; vacuum and
    air_valve later on the same relay boards), `read()` -> SwitchState naming `(name,)` (on, as the device reads it back),
    `command(SwitchCommand)` on or off. Its settings are robot_msgs' SwitchConfig (watchdog_timeout s, 0 = latched)."""

    kind: str

    def read(self) -> SwitchState: ...

    def command(self, command: SwitchCommand) -> None: ...

    def settings(self) -> SwitchConfig: ...

    def configure(self, changes: SwitchConfig) -> SwitchConfig: ...


@runtime_checkable
class CanBusDriver(PartDriver, Protocol):
    """A CAN / CAN-FD adapter's driver (robot_drivers' can_bus outside, CAN_BUS; driver_moteus' FdcanusbPart):
    `read()` -> CanBusStatus (bus state, frame / error counts, bitrates, the adapter's address), settings robot_msgs'
    CanBusConfig (bitrates, FD, termination). Sensor-like: no `command()`; the frames are the servos' business."""

    def read(self) -> CanBusStatus: ...

    def settings(self) -> CanBusConfig: ...

    def configure(self, changes: CanBusConfig) -> CanBusConfig: ...


@runtime_checkable
class ServoBusDriver(PartDriver, Protocol):
    """Every servo on one CAN adapter (driver_moteus' MoteusBusPart): `channels` {joint name: CAN id}, known when the
    driver is built (from the hardware description, never discovered), `command(ServoCommand)` latches targets for any
    subset of the channels (no frame sent), `exchange(command=None)` -> ONE bounded exchange with every board, a
    ServoState naming every channel with one stamp (a channel not heard reads NaN and is named in
    `header.meta["not_heard"]`), `read()` = `exchange(None)`. Its settings are the bus's own caps, a ServoConfig.

    Zach, 2026-12-12: "we basically never communciate directly to each servo." "the simplest would be for us to just
    know ahead of time which servos are on what bus. that is important hardware information." "You have a bus. you can
    always send a message toa single servo on the bus by address by id basically.." """

    channels: dict

    def read(self) -> ServoState: ...

    def exchange(self, command: ServoCommand | None = None) -> ServoState: ...

    def command(self, command: ServoCommand) -> None: ...

    def settings(self) -> ServoConfig: ...

    def configure(self, changes: ServoConfig) -> ServoConfig: ...


PART_DRIVER_CALLS = ("status", "settings", "configure", "utilities", "run")
DRIVER_CALLS: dict[type, tuple[str, ...]] = {
    PartDriver: PART_DRIVER_CALLS,
    ServoDriver: ("read", "command", *PART_DRIVER_CALLS),
    CameraDriver: ("read", "camera_info", *PART_DRIVER_CALLS),
    ConveyorDriver: ("read", "command", *PART_DRIVER_CALLS),
    SwitchDriver: ("read", "command", *PART_DRIVER_CALLS),
    CanBusDriver: ("read", *PART_DRIVER_CALLS),
    ServoBusDriver: ("exchange", "read", "command", *PART_DRIVER_CALLS),
}
"""Each protocol's calls, in the order a refusal names them."""

DRIVER_ATTRIBUTES: dict[type, dict[str, type]] = {PartDriver: {"name": str}, ServoDriver: {"name": str},
                                                  CameraDriver: {"name": str, "kind": str},
                                                  ConveyorDriver: {"name": str},
                                                  SwitchDriver: {"name": str, "kind": str},
                                                  CanBusDriver: {"name": str},
                                                  ServoBusDriver: {"name": str, "channels": dict}}
"""Each protocol's data attributes and their types."""


PROTOCOLS: dict[str, type] = {
    "servo": ServoDriver, "camera/rgb": CameraDriver, "camera/rgbd": CameraDriver,
    "camera/hyperspectral": CameraDriver, "conveyor": ConveyorDriver, "switch/light": SwitchDriver,
    "can_bus": CanBusDriver,
}
"""The Protocol each part type's driver implements, by contract key (robot_drivers' CONTRACTS keys). WHY here
(Zach, 2026-12-11: "the driver run kind of ends once you wrap it with the driver protocol"): a driver's last rung is
this Protocol, and robot_drivers reads this table without importing like_keras (this module is stdlib + robot_msgs)."""


def protocol_for(key: str) -> type:
    """The Protocol a `key` part type's driver implements: its own, or `PartDriver` (the calls every part answers) for a
    type with none yet (gripper, encoder, compute, ...)."""
    return PROTOCOLS.get(key, PartDriver)


def missing_calls(driver: Any, protocol: type) -> tuple[str, ...]:
    """The calls and attributes of `protocol` that `driver` lacks (or has with the wrong type); () when it conforms.

    WHY not only `isinstance(driver, protocol)`: a runtime_checkable Protocol says yes or no; a refusal must name what
    is missing, so the fix is one line."""
    calls = DRIVER_CALLS.get(protocol) or _calls_of(protocol)
    attributes = DRIVER_ATTRIBUTES.get(protocol) or _attributes_of(protocol)
    missing = [call for call in calls if not callable(getattr(driver, call, None))]
    missing += [name for name, kind in attributes.items()
                if not isinstance(getattr(driver, name, None), kind if isinstance(kind, type) else object)]
    return tuple(missing)


def _protocol_bases(protocol: type) -> list[type]:
    return [cls for cls in reversed(protocol.__mro__) if cls not in (object, Protocol) and cls.__module__ != "typing"]


def _calls_of(protocol: type) -> tuple[str, ...]:
    """A Protocol defined elsewhere (a part type of your own, docs/how-to/write-your-own-component.md): its own calls
    after the inherited ones, as DRIVER_CALLS orders them."""
    names: list[str] = []
    for cls in _protocol_bases(protocol):
        own = DRIVER_CALLS.get(cls) or tuple(name for name, value in vars(cls).items()
                                             if callable(value) and not name.startswith("_"))
        names += [name for name in own if name not in names]
    return tuple([name for name in names if name not in PART_DRIVER_CALLS] +
                 [name for name in names if name in PART_DRIVER_CALLS])


def _attributes_of(protocol: type) -> dict[str, Any]:
    """A Protocol defined elsewhere: its data attributes (annotated, not called); the type is checked when it is a class
    (annotations under `from __future__ import annotations` are strings, so then only presence is checked)."""
    found: dict[str, Any] = {}
    for cls in _protocol_bases(protocol):
        found.update(DRIVER_ATTRIBUTES.get(cls) or {name: kind for name, kind in vars(cls).get("__annotations__", {}).items()
                                                    if not name.startswith("_")})
    return found


__all__ = ["DRIVER_ATTRIBUTES", "DRIVER_CALLS", "PROTOCOLS", "protocol_for", "CameraDriver", "CanBusDriver", "ConveyorDriver", "PartDriver", "ServoBusDriver", "ServoDriver", "SwitchDriver",
           "missing_calls"]
