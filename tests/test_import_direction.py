"""robot_components imports only {stdlib, robot_msgs, like_keras, robot_components}; its driver protocols import only
{stdlib, robot_msgs}, so a driver can name them without like_keras (docs/peps/0002).

Held red: planted violations must fail the same checker, so a checker that passes everything cannot pass this file.
"""

from __future__ import annotations

import ast
import subprocess
import sys
from pathlib import Path

SRC = Path(__file__).resolve().parents[1] / "src" / "robot_components"
# WHY robot_state_machine (Zach, 2026-12-10, "each diagnostics component to have like a state machine"): the cell steps
# its status table as an SCXML machine (docs/peps/0004).
ALLOWED = {"robot_msgs", "like_keras", "robot_state_machine", "robot_diagnostics",
           "robot_components"}
PROTOCOL_ALLOWED = {"robot_msgs"}  # driver_protocols.py: what a driver may import to name its protocol
# WHY two pinned exceptions (like_keras CONTRACT §15 A75, 2026-12-10): the robot adapter moved here from like_keras.
# hardware.py's generated parts ARE robot_models Contracts, so it looks them up (contract_of, utility_result: lazily,
# when a part is wrapped); hardware_interface.py's arrays are numpy, robot_msgs' own dependency. Nothing else may.
# WHY ladder.py may import pytest (2026-12-11, the component ladder moved here from robot_drivers' D3/D4): its
# ComponentRulers is a pytest base class, as robot_drivers.driver_rulers is; pytest loads lazily, only when a ruler skips.
MOVED = {"hardware.py": {"robot_models"}, "hardware_interface.py": {"numpy"}, "ladder.py": {"pytest"}}


def roots(source: str) -> set[str]:
    found = set()
    for node in ast.walk(ast.parse(source)):
        if isinstance(node, ast.Import):
            found.update(alias.name.split(".")[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
            found.add(node.module.split(".")[0])
    return {root for root in found if root not in sys.stdlib_module_names and root != "__future__"}


def violations(src: Path = SRC) -> list[str]:
    bad = []
    for path in sorted(src.rglob("*.py")):
        allowed = PROTOCOL_ALLOWED if path.name == "driver_protocols.py" else ALLOWED | MOVED.get(path.name, set())
        bad += [f"{path.name}: imports {root}" for root in sorted(roots(path.read_text(encoding="utf-8")) - allowed)]
    return bad


def test_the_package_imports_robot_msgs_and_like_keras_only():
    assert violations() == []


def test_the_checker_goes_red_on_robot_models_numpy_and_like_keras_in_the_protocols(tmp_path):
    (tmp_path / "servo.py").write_text("import robot_models\nimport numpy\n")
    (tmp_path / "driver_protocols.py").write_text("from like_keras.component import Component\n")
    assert violations(tmp_path) == ["driver_protocols.py: imports like_keras", "servo.py: imports numpy",
                                    "servo.py: imports robot_models"]


def test_the_driver_protocols_import_without_like_keras():
    """Zach, 2026-12-10: "the CameraDriver is just normal pstd library python you don't know abytnign about the
    compnetns". A process where importing like_keras raises can still load the protocols."""
    code = ("import sys, importlib.util\n"
            "sys.modules['like_keras'] = None\n"
            "spec = importlib.util.spec_from_file_location('protocols', sys.argv[1])\n"
            "module = importlib.util.module_from_spec(spec)\n"
            "spec.loader.exec_module(module)\n"
            "assert module.ServoDriver and module.CameraDriver\n"
            "assert 'like_keras' not in [m for m in sys.modules if sys.modules[m] is not None]\n")
    subprocess.run([sys.executable, "-c", code, str(SRC / "driver_protocols.py")], check=True)
