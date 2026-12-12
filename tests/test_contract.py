"""contract.json (versioning/1 §10): the committed contract is the live classes', a describe() row and a contract row
agree, and `diff` calls a renamed or retyped port breaking and a new field added."""
from __future__ import annotations

import copy
import pathlib
import subprocess
import sys
import uuid

import like_keras as lk
from robot_drivers import GenericServoDriver

import robot_components as rc
from robot_components import contract

ROOT = pathlib.Path(__file__).resolve().parents[1]


def test_committed_contract_is_the_live_classes():
    assert contract.load() == contract.build(), "stale: uv run python tools/contract.py write (+ a changes/ fragment)"


def test_the_hash_is_the_components_canonical_json():
    document = contract.load()
    assert document["contract_hash"] == contract.contract_hash(document["components"])
    assert document["contract_hash"].startswith("sha256:") and len(document["contract_hash"]) == 7 + 64


def test_a_contract_row_is_what_describe_says():
    """The ports are spelled as like_keras's datasheet spells them, so a describe() row and a contract row compare."""
    with lk.System(f"cell_{uuid.uuid4().hex[:6]}") as cell:
        servo = rc.ServoComponent(driver=GenericServoDriver("hinge"))
        servo()
    deployment = lk.Deployment(cell)
    deployment.place(servo, hz=10)
    (row,) = deployment.describe()["components"].values()
    described = {name: {"dir": spec["dir"], "type": spec["type"], "monitor": bool(spec.get("monitor"))}
                 for name, spec in row["ports"].items()}
    assert described == contract.load()["components"]["ServoComponent"]["ports"]
    assert row["impl"] == contract.load()["components"]["ServoComponent"]["impl"]


def test_a_renamed_port_is_breaking():
    old = contract.load()
    new = copy.deepcopy(old)
    ports = new["components"]["ServoComponent"]["ports"]
    ports["dx"] = ports.pop("diagnostics")
    changes = contract.diff(old, new)
    assert contract.Change("breaking", "ServoComponent: port diagnostics removed") in changes
    assert contract.Change("added", "ServoComponent: new port dx") in changes
    assert changes[0].kind == "breaking"


def test_a_retyped_port_is_breaking():
    old = contract.load()
    new = copy.deepcopy(old)
    new["components"]["CameraComponent"]["ports"]["current_state"]["type"] = "sensor/CompressedImage"
    (change,) = contract.diff(old, new)
    assert change.kind == "breaking" and "current_state changed" in change.text


def test_a_new_field_is_added():
    old = contract.load()
    new = copy.deepcopy(old)
    new["components"]["SwitchComponent"]["config"]["debounce_s"] = "float"
    assert contract.diff(old, new) == [contract.Change("added", "SwitchComponent: new config field debounce_s")]


def test_no_change_is_no_diff():
    assert contract.diff(contract.load(), contract.build()) == []


def test_the_check_command_passes_on_the_committed_file():
    result = subprocess.run([sys.executable, str(ROOT / "tools" / "contract.py"), "check"], capture_output=True,
                            text=True)
    assert result.returncode == 0, result.stdout + result.stderr
