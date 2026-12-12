"""Any driver as its part type's like_keras component: the registry of robot components you can add to a system.

    from robot_drivers import IdealServo, IdealGripper
    from robot_components import component

    servo = component(IdealServo("hinge"))       # ServoComponent, the driver inside
    claw = component(IdealGripper("claw"))       # no class for a gripper yet: robot_components.hardware's ContractPart

WHY here and not in robot_drivers (Zach, 2026-12-11): "robot component almost has like the registry of robot components
that you can add to the system ... everything else is just really kind of like pure functional standard library. And
then we only add the asynchronous stuff ... right at the end". So robot_drivers and every driver_* package stay plain
Python, and this package is the only layer that knows like_keras. robot_drivers.component is a deprecated shim over
this module (docs/peps/0002, amendment 2026-12-11).

How a driver's part type is found (the rule robot_drivers' `contract_of` used, ported, behaviour unchanged):
- **Not by Protocol alone.** The protocols (driver_protocols.py) name the calls, but a servo, a conveyor and a gripper
  answer the same ones (read, command, settings, ...), and an encoder, a computer and a CAN bus the same read-only set.
  What tells them apart is the settings type a driver returns, and a camera's (or switch's) `kind`. The class's own
  Protocol is still the gate: PartComponent refuses a driver that lacks one of its calls, as before.
- **Typed rows by robot_msgs config type + kind** (`TYPED`): servo, the three cameras, the light switch and the CAN
  bus need nothing beyond robot_msgs to be recognised.
- **Otherwise the outside's own Contract, declared beside its settings type**: a settings dataclass that is not a
  robot_msgs message (robot_drivers' ConveyorSettings, GripperSettings, ...) lives in the module that declares its
  part type's Contract (robot_drivers.conveyor's CONVEYOR). That module is already loaded (the driver just returned an
  instance of it), so it is read from `sys.modules`, never imported: robot_components does not import robot_drivers
  (tests/test_import_direction.py). A key in `COMPONENT_CLASS` goes in its class (the conveyor); any other goes in
  `robot_components.hardware.part_component`, the generated per-contract wrapper.
"""

from __future__ import annotations

import sys
from typing import Any

from robot_msgs.control import CanBusConfig, ServoConfig, SwitchConfig
from robot_msgs.sensor import CameraConfig

# WHY keys and class names, not the classes (as robot_drivers held it): io-monitor and the drivers read this table by
# key, and a class name is what a deployment sheet records.
COMPONENT_CLASS: dict[str, str] = {
    "servo": "ServoComponent", "conveyor": "ConveyorComponent", "camera/rgb": "CameraComponent",
    "camera/rgbd": "RgbdCameraComponent", "camera/hyperspectral": "HyperspectralCameraComponent",
    "switch/light": "SwitchComponent", "can_bus": "CanBusComponent"}
"""The robot_components class each part type's driver goes inside, by contract key; any other key uses
robot_components.hardware's generated wrapper."""

TYPED: dict[tuple[type, str], str] = {
    (ServoConfig, ""): "servo",
    (CameraConfig, "rgb"): "camera/rgb",
    (CameraConfig, "rgbd"): "camera/rgbd",
    (CameraConfig, "hyperspectral"): "camera/hyperspectral",
    (SwitchConfig, "light"): "switch/light",
    (CanBusConfig, ""): "can_bus",
}
"""(robot_msgs config type, kind) -> contract key: the part types recognised from robot_msgs alone. A row's kind ""
matches any kind, as a kind-less Contract does."""


REGISTERED: dict[str, type] = {}
"""Component classes added from outside this package (`register`), by part type key."""
REGISTERED_TYPED: dict[tuple[type, str], str] = {}
"""(config type, kind) -> key for the registered part types: how `component(driver)` recognises their drivers."""


def register(key: str, cls: type, *, config_type: type | None = None, kind: str = "",
             settings_type: type | None = None) -> type:
    """Add `cls` (a RobotComponent subclass taking `driver=`) as the component of part type `key`. With `config_type`
    (and `kind`), `component(driver)` recognises a driver of that type by the config its `settings()` returns, as the
    stock types are; without it, pass `contract=` (anything with `.key`). Returns `cls`, so it also works as a class
    decorator's body. `settings_type=` is the deprecated spelling of `config_type=` (robot_msgs 0.37: Settings is Config;
    kept until every caller is swept).

    WHY a registry you add to rather than a table you edit (Zach, 2026-12-11: "if you want to extend it, you should
    just ... import the base component and then you can implement it yourself"): a new part type lives in its own repo
    beside its driver; this package is not edited for it. A built-in key is refused: the stock table stays the stock."""
    if key in COMPONENT_CLASS:
        raise ValueError(f"{key!r} is a stock part type ({COMPONENT_CLASS[key]}); register a new key")
    if config_type is not None and settings_type is not None and config_type is not settings_type:
        raise TypeError("register(): pass config_type= only (settings_type= is its deprecated spelling)")
    config_type = config_type if config_type is not None else settings_type
    REGISTERED[key] = cls
    if config_type is not None:
        REGISTERED_TYPED[(config_type, kind)] = key
    return cls


def _outside_contract(settings_type: type, kind: str) -> Any:
    """The Contract declared beside `settings_type` in its own (already loaded) module, or None. Duck-typed: a
    robot_models Contract has `part_type`, `settings_type`, `kind` and `key`."""
    module = sys.modules.get(settings_type.__module__)
    found = {id(value): value for value in vars(module).values()
             if all(hasattr(value, a) for a in ("part_type", "settings_type", "kind", "key"))
             and not isinstance(value, type) and value.settings_type is settings_type
             and (not value.kind or value.kind == kind)} if module else {}
    return next(iter(found.values())) if len(found) == 1 else None


def contract_key(driver: Any) -> str:
    """The part type key `driver` answers (servo, camera/rgbd, conveyor, gripper, ...), from its settings type and
    `kind`. Raises TypeError naming `contract=` when no outside describes it."""
    key, _ = _detect(driver)
    return key


def _detect(driver: Any) -> tuple[str, Any]:
    settings_type = type(driver.settings())
    kind = getattr(driver, "kind", "")
    key = (TYPED.get((settings_type, kind)) or TYPED.get((settings_type, ""))
           or REGISTERED_TYPED.get((settings_type, kind)) or REGISTERED_TYPED.get((settings_type, "")))
    if key is not None:
        return key, None
    contract = _outside_contract(settings_type, kind)
    if contract is None:
        raise TypeError(f"{type(driver).__name__}: cannot tell its contract from {settings_type.__name__} "
                        f"(kind {kind!r}); pass contract=")
    return contract.key, contract


def component(driver: Any, contract: Any = None, **options: Any) -> Any:
    """`driver` inside the like_keras component of its part type. `contract` (a robot_models Contract) skips detection.
    `options` go to the component (a robot_components class: its Config fields; the generated wrapper: `robot`, `hz`)."""
    if contract is not None:
        key = contract.key
    else:
        key, contract = _detect(driver)
    if key in REGISTERED:
        return REGISTERED[key](driver=driver, **options)
    name = COMPONENT_CLASS.get(key)
    if name is not None:
        import robot_components  # noqa: PLC0415  WHY lazily: robot_components/__init__ imports this module

        return getattr(robot_components, name)(driver=driver, **options)
    if contract is None:  # a typed robot_msgs row with no class: none today; detection would have to name a Contract
        raise TypeError(f"{type(driver).__name__}: part type {key!r} has no component class; pass contract=")
    from robot_components.hardware import part_component  # noqa: PLC0415

    return part_component(driver, contract, **options)


__all__ = ["COMPONENT_CLASS", "REGISTERED", "REGISTERED_TYPED", "TYPED", "component", "contract_key", "register"]
