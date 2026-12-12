"""The component readiness ladder, C0-C2: a driver that already satisfies its Protocol, climbed inside its component.

    from robot_drivers import SERVO, IdealServo
    from robot_components.ladder import ComponentCase, ComponentRulers

    class TestMyServo(ComponentRulers):                    # in a test file: pytest collects one test per level
        case = ComponentCase("my servo", lambda: IdealServo("hinge"), SERVO,
                             command=lambda: ServoCommand(name=("hinge",), position=np.array([0.05])),
                             moved=lambda before, after: after.position[0] != before.position[0])

| level | what | oracle | ruler |
|---|---|---|---|
| C0 | wraps: `component(driver)` gives the type's component; a driver missing a Protocol call is refused, named | `driver_protocols.PROTOCOLS` + `registry.COMPONENT_CLASS` | `test_c0_wraps` (`check_wraps`) |
| C1 | ports: current_state / current_config / diagnostics (ok) after an update, set_config read back, a dry-run utility answered on `response`, an actuator's set_state takes effect | the component's own ports | `test_c1_ports` (`check_ports`) |
| C2 | RobotDx: io-monitor's component subscriber reads it through its exposed like_keras ports and every field of the type's page fills; a utility called through like_keras on `request` answers | RobotDx's own code (plugins/component_subscriber.py) | `test_c2_robotdx` (`check_robotdx`; skipped only where io-monitor is not on this machine) |

WHY here and not in robot_drivers (Zach, 2026-12-11): "the driver run kind of ends once you wrap it with the driver
protocol ... The driver shouldn't really depend on the component stuff ... it's not really up for the driver to have to
focus on getting the components to show up in robot.dx either then. That is part of this job ... more Unix philosophy";
"we want to make sure that they can show up in robot.dx and we can communicate with them through the thing." So the
driver ladder (robot_drivers.ladder, D0-D3) ends at the Protocol, and these levels (the old D3 "like_keras component" and
D4 "RobotDx") are judged here, per component type (tests/test_component_ladder.py).

Imports robot_msgs and robot_components at module level; like_keras when a component is served (C2), pytest only when a
ruler skips (`ComponentRulers`, a pytest base class as robot_drivers.driver_rulers is).
"""

from __future__ import annotations

import dataclasses
import importlib.util
import json
import os
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from types import ModuleType
from typing import Any, ClassVar

from robot_msgs.interaction import CommandRequest
from robot_msgs.std import Header

from robot_components.driver_protocols import missing_calls, protocol_for
from robot_components.registry import COMPONENT_CLASS, component, contract_key


@dataclass(frozen=True)
class Level:
    """One rung of the component ladder."""

    key: str
    title: str
    what: str
    oracle: str
    ruler: str


LEVELS: tuple[Level, ...] = (
    Level("C0", "wraps", "component(driver) gives the part type's component; a driver missing a call of its "
          "Protocol is refused, naming the call", "driver_protocols.PROTOCOLS + registry.COMPONENT_CLASS",
          "test_c0_wraps"),
    Level("C1", "ports", "the standard robot ports work: current_state / current_config / diagnostics (ok) after an "
          "update, set_config read back, a dry-run utility answered on response, an actuator's set_state takes effect",
          "the component's own ports", "test_c1_ports"),
    Level("C2", "RobotDx", "RobotDx reads the component through its exposed like_keras ports and every field of the "
          "type's page fills; a utility called through like_keras on the request port answers",
          "io-monitor's component subscriber (plugins/component_subscriber.py)", "test_c2_robotdx"),
)
LEVEL = {level.key: level for level in LEVELS}


@dataclass(frozen=True)
class ComponentCase:
    """One driver to climb the ladder: `make` builds a fresh driver; `contract` is its part type's robot_models
    Contract (robot_drivers' SERVO, CAMERA_RGBD, ...). An actuator also gives `command` (a set_state value) and
    `moved(before, after)` (True once current_state shows the command took effect)."""

    name: str
    make: Callable[[], Any]
    contract: Any
    command: Callable[[], Any] | None = None
    moved: Callable[[Any, Any], bool] | None = None
    steps: int = 60  # updates a command may take to show (a servo's ramp, a belt's acceleration)


# RobotDx (io-monitor) on this machine: C2 runs its component subscriber, the one way RobotDx reaches a part.
ROBOTDX_ROOT = Path(os.environ.get("ROBOTDX_ROOT", "/home/bam/io-monitor"))
UTILITY = "check_comms"  # every part type's contract offers it (robot_drivers' CONTRACTS); dry run, no side effect
DRY_RUN = (1.0,)


def robotdx_subscriber(root: Path | None = None) -> ModuleType | None:
    """io-monitor's plugins/component_subscriber.py, loaded by path (a script RobotDx runs, not a package to depend on);
    None where RobotDx is not on this machine (set ROBOTDX_ROOT)."""
    script = (root or ROBOTDX_ROOT) / "plugins" / "component_subscriber.py"
    if not script.is_file():
        return None
    spec = importlib.util.spec_from_file_location("robotdx_component_subscriber", script)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _request(verb: str) -> CommandRequest:
    return CommandRequest(header=Header(stamp=0.0), request_id="ladder", source="robot_components.ladder", text=verb,
                          verb=verb, args=DRY_RUN)


def check_wraps(driver: Any, contract: Any = None) -> Any:
    """C0: `driver` satisfies its part type's Protocol and goes inside the type's component. Returns the component;
    raises AssertionError naming what is missing."""
    key = contract.key if contract is not None else contract_key(driver)
    protocol = protocol_for(key)
    missing = missing_calls(driver, protocol)
    assert not missing, f"{type(driver).__name__}: lacks {list(missing)} of {protocol.__name__} (a {key!r} driver)"
    box = component(driver, contract)
    expected = COMPONENT_CLASS.get(key)
    if expected is not None:
        assert type(box).__name__ == expected, f"{type(driver).__name__} went in {type(box).__name__}, not {expected}"
    else:
        from robot_components.hardware import ContractPart  # noqa: PLC0415

        assert isinstance(box, ContractPart), f"{type(driver).__name__} ({key!r}) went in {type(box).__name__}"
    return box


def _one_change(config: Any) -> tuple[str, float] | None:
    """The settings change C1 asks for: the first positive number in the read-back settings, halved. WHY the same rule as
    robot_drivers' conformance (`_derived_change`): a driver's D2 suite already accepts it, so a refusal here is the
    component's, never a setting the driver fixes (IdealCamera's frame_rate)."""
    if not dataclasses.is_dataclass(config):
        return None
    for field in dataclasses.fields(config):
        value = getattr(config, field.name)
        if isinstance(value, (int, float)) and not isinstance(value, bool) and value > 0:
            return field.name, float(value) * 0.5
    return None


def check_ports(case: ComponentCase) -> Any:
    """C1: the component's standard ports work (see LEVELS). Returns the component; raises AssertionError naming the
    port that did not."""
    box = check_wraps(case.make(), case.contract)
    who = f"{case.name} in {type(box).__name__}"
    if case.contract.key not in COMPONENT_CLASS:
        # the generated wrapper (robot_components.hardware): its own ports, the part's answers passed on
        out = box.update()
        assert out.read is not None, f"{who}: no read after an update"
        assert out.settings is not None, f"{who}: no settings after an update"
        response = box.update(utility_request=_request(UTILITY)).utility_response
        assert response is not None and response.status == "done", f"{who}: utility_request {UTILITY}: {response}"
        return box
    out = box.update()
    assert out.current_state is not None, f"{who}: no current_state after an update"
    assert out.diagnostics is not None and out.diagnostics.level == "ok", f"{who}: diagnostics {out.diagnostics}"
    config = out.current_config
    assert config is not None, f"{who}: no current_config after an update"
    response = box.update(request=_request(UTILITY)).response
    assert response is not None and response.status == "done", f"{who}: request {UTILITY} (dry run): {response}"
    if case.command is not None:
        before = box.update().current_state
        for _ in range(case.steps):
            out = box.update(set_state=case.command())
            assert box.state.refusal == "", f"{who}: set_state refused: {box.state.refusal}"
            if case.moved(before, out.current_state):
                break
        else:
            raise AssertionError(f"{who}: set_state took no effect on current_state in {case.steps} updates")
        assert out.diagnostics.level == "ok", f"{who}: diagnostics after set_state {out.diagnostics}"
    # WHY after the command: a halved setting (a servo's max_effort) may rightly make the move's diagnostics warn
    change = _one_change(config)
    if change is not None:
        name, value = change
        out = box.update(set_config=dataclasses.replace(type(config)(), **{name: value}))
        assert box.state.refusal == "", f"{who}: set_config {name}={value} refused: {box.state.refusal}"
        back = getattr(out.current_config, name, None)
        assert back is not None and abs(float(back) - value) <= 1e-9 * max(1.0, abs(value)), (
            f"{who}: set_config {name}={value}, current_config reads back {back!r}")
    return box


def _owner(box: Any) -> Any:
    """`box` alone in a like_keras Deployment, every port exposed: what robot_drivers' launcher builds for a plugged part."""
    import like_keras as lk  # noqa: PLC0415

    system = lk.System("owner")
    system.add(box, "part")
    system.expose(*(getattr(system.part, port) for port in type(box)._lk_ports))
    deployment = lk.Deployment(system)
    deployment.place(system.part, hz=50.0)
    return deployment


def call_utility(subscriber: ModuleType, box: Any, verb: str = UTILITY, *, dry_run: bool = True) -> dict:
    """RobotDx's command path (io-monitor's `act`): serve `box`, find its row's `request` port in the owner's DESCRIBE
    sheet, `lk call` it, and decode the `response` as RobotDx does. Returns the decoded UtilityResult dict."""
    from like_keras import ports  # noqa: PLC0415

    deployment = _owner(box)
    deployment.start()
    try:
        address = deployment.describe()["attach"]["socket"]
        client = ports.PortClient(address, f"robot_components ladder pid {os.getpid()}", timeout_s=2.0)
        try:
            rows = subscriber.owner_rows(client.sheet, {})
            assert len(rows) == 1 and rows[0]["request"], f"the owner exposes no request port: {rows}"
            # WHY the reply port named: the default owner exposes `request` / `response`, and `lk call` pairs a reply
            # on its own only for `<x>_request` / `<x>_response` (io-monitor's act passes none: follow-up there).
            reply = next(name for name, ref in client.sheet.get("exposed", {}).items() if ref.endswith(".response"))
            text = json.dumps({"verb": verb, "args": list(DRY_RUN) if dry_run else []})
            found = ports.call(client, rows[0]["request"], text, reply_spec=reply, timeout_s=10.0)
        finally:
            client.close()
    finally:
        deployment.stop()
    return subscriber.decode_reply(found["reply"])


def check_robotdx(case: ComponentCase, subscriber: ModuleType) -> None:
    """C2: RobotDx reads the component through its exposed like_keras ports, every field of the type's page fills, the
    fill check can say no, and a utility called through like_keras answers. Raises AssertionError naming what failed."""
    contract = case.contract
    assert contract.key in COMPONENT_CLASS, (
        f"{case.name}: robot_components has no component class for {contract.key!r}, so RobotDx has no way to it (it "
        "talks to a part only through its like_keras component): add one to registry.COMPONENT_CLASS")
    got, missing, address = subscriber.read_component(component(case.make(), contract), name="c2")
    assert not missing, f"{case.name}: ports RobotDx subscribed to sent nothing: {missing}"
    lines = subscriber.records_for("part", case.name, contract.key, got, missing, source="c2", period_s=1.0,
                                   address=address)
    statuses = [line for line in lines if line["record"] == "status"]
    assert [line["level"] for line in statuses] == ["ok"], f"{case.name}: the component's diagnostics: {statuses}"
    readings = [line for line in lines if line["record"] == "reading"]
    assert len(readings) == 1 and readings[0]["page"] == contract.key, lines
    page = subscriber.page_json(contract)
    assert page is not None, f"{contract.key} has no page: RobotDx has nothing to fill"
    empty = subscriber.empty_fields(page, readings[0], subscriber.optional_fields(contract))
    assert not empty, f"{case.name}: RobotDx's {contract.key} page leaves these empty: {empty}"
    assert subscriber.empty_fields(page, {**readings[0], "value": {}}), "an empty state filled the page: C2 cannot say no"
    result = call_utility(subscriber, component(case.make(), contract))
    assert result["ok"] and result["dry_run"], f"{case.name}: {UTILITY} through like_keras answered {result}"


class ComponentRulers:
    """Inherit and set `case` (a ComponentCase); pytest collects `test_c0_wraps`, `test_c1_ports`, `test_c2_robotdx`."""

    case: ClassVar[ComponentCase]

    def test_c0_wraps(self) -> None:
        check_wraps(self.case.make(), self.case.contract)

    def test_c1_ports(self) -> None:
        check_ports(self.case)

    def test_c2_robotdx(self) -> None:
        import pytest  # noqa: PLC0415  WHY lazily: only a ruler that skips needs it; the runtime never does

        if self.case.contract.key not in COMPONENT_CLASS:
            pytest.skip(f"{self.case.contract.key!r} has no robot_components class yet (the generated wrapper): RobotDx "
                        "reaches a part only through a typed component")
        subscriber = robotdx_subscriber()
        if subscriber is None:
            pytest.skip(f"C2 runs RobotDx's component subscriber: {ROBOTDX_ROOT}/plugins/component_subscriber.py is not "
                        "on this machine (set ROBOTDX_ROOT)")
        check_robotdx(self.case, subscriber)


__all__ = ["LEVEL", "LEVELS", "ComponentCase", "ComponentRulers", "Level", "ROBOTDX_ROOT", "call_utility",
           "check_ports", "check_robotdx", "check_wraps", "robotdx_subscriber"]
