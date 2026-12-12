"""Port API v1 (PEP 0013): the live classes match robot_components.api's frozen table, name for name and type for type.

A failure here means a port's name, direction or type changed. That is an API change: update api.py's table, bump
API_VERSION's major and the package's major together, and say so in a PEP. Do not edit this test to make it pass.
"""
from __future__ import annotations

import pathlib
import tomllib

import pytest
from like_keras.component import In, Out

import robot_components as rc
from robot_components import api

ROOT = pathlib.Path(__file__).resolve().parents[1]


def live_ports(cls: type) -> dict[str, tuple[str, str]]:
    found: dict[str, tuple[str, str]] = {}
    for klass in reversed(cls.__mro__):
        for name, value in vars(klass).items():
            if isinstance(value, (In, Out)):
                found[name] = ("out" if value.output else "in", api.type_name(value.type))
    return found


def table_type(spec: api.PortSpec) -> str:
    """The live type the table's spelling stands for: `str (...)` is str, `object (...)` is object."""
    return spec.type.split(" ", 1)[0]


def live_class(name: str) -> type:
    if hasattr(rc, name):
        return getattr(rc, name)
    from robot_components import hardware_interface
    return getattr(hardware_interface, name)


@pytest.mark.parametrize("class_name", sorted(api.COMPONENTS))
def test_each_stock_class_has_exactly_the_api_ports(class_name):
    live = live_ports(live_class(class_name))
    table = {p.name: (p.direction, table_type(p)) for p in api.COMPONENTS[class_name]}
    assert live == table


def test_standard_ports_are_every_robot_component_s():
    assert tuple(p.name for p in api.STANDARD if p.direction == "in") == rc.STANDARD_INPUTS
    assert tuple(p.name for p in api.STANDARD if p.direction == "out") == rc.STANDARD_OUTPUTS


def test_every_registry_class_is_in_the_api():
    assert set(rc.COMPONENT_CLASS.values()) <= set(api.COMPONENTS)


def test_generated_part_ports_match_the_api():
    from robot_components import hardware
    ports = hardware._ports("sensor/JointState", "control/ServoCommand", "control/ServoConfig")
    assert [(name, "out" if port.output else "in") for name, port in ports.items()] == \
        [(p.name, p.direction) for p in api.GENERATED_PART]


def test_every_alias_points_at_an_api_port_and_shadows_nothing():
    names = {p.name for specs in (api.STANDARD, *api.COMPONENTS.values()) for p in specs}
    generated = {p.name for p in api.GENERATED_PART}
    for alias, target in api.PORT_ALIASES.items():
        assert target in names | generated, alias
        for class_name in api.COMPONENTS:
            cls = live_class(class_name)
            if alias in live_ports(cls):
                continue  # the generated names are ports there; the alias works the other way
            assert not hasattr(cls, alias), f"{class_name}.{alias} is a member, so it cannot be an alias"


def test_an_alias_resolves_to_the_same_port_on_a_component():
    from robot_drivers import GenericServoDriver
    servo = rc.component(GenericServoDriver("hinge"))
    assert servo.dx == servo.diagnostics
    assert servo.utility_response == servo.response
    assert servo.command == servo.set_state
    with pytest.raises(AttributeError):
        servo.not_a_port


def test_retired_names_say_what_replaced_them():
    with pytest.raises(KeyError, match="lifecycle, mode and activity"):
        api.canonical("status")
    assert api.canonical("dx") == "diagnostics"
    assert api.canonical("current_state") == "current_state"


def test_the_reference_page_is_the_generated_table():
    page = (ROOT / "docs/reference/api.md").read_text()
    assert api.markdown() in page, "docs/reference/api.md is stale: paste robot_components.api.markdown() into it"


def test_api_major_is_the_package_major():
    version = tomllib.loads((ROOT / "pyproject.toml").read_text())["project"]["version"]
    assert version.split(".")[0] == api.API_VERSION.split(".")[0]
