"""Write, check or diff contract.json: every stock component's ports and config fields (versioning/1 §10).

    uv run python tools/contract.py write                    # regenerate src/robot_components/contract.json
    uv run python tools/contract.py check                    # exit 1 if contract.json is stale (CI runs this)
    uv run python tools/contract.py diff --against v1.0.0    # breaking / added since a git ref; exit 1 on breaking

`diff` reads the ref's contract.json, or, for a ref from before contract.json existed, builds it from the ref's own
classes (its src/ exported to a temporary folder, read by today's contract.py). tools/release.py runs it against
`v<current>` and refuses a release whose breaking changes have no `breaking` fragment.
"""

from __future__ import annotations

import argparse
import json
import pathlib
import shutil
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from robot_components import contract  # noqa: E402

RELATIVE = contract.PATH.relative_to(ROOT / "src").as_posix()  # robot_components/contract.json


def at_ref(ref: str) -> dict:
    """The contract as it was at git `ref`."""
    shown = subprocess.run(["git", "-C", str(ROOT), "show", f"{ref}:src/{RELATIVE}"], capture_output=True, text=True)
    if shown.returncode == 0:
        return json.loads(shown.stdout)
    with tempfile.TemporaryDirectory() as folder:
        archive = subprocess.run(["git", "-C", str(ROOT), "archive", ref, "src"], capture_output=True, check=True)
        subprocess.run(["tar", "-x", "-C", folder], input=archive.stdout, check=True)
        source = pathlib.Path(folder) / "src"
        if not (source / "robot_components" / "api.py").exists():
            raise SystemExit(f"{ref} has no robot_components/api.py: no stock class list to build a contract from")
        shutil.copy(contract.PATH.with_suffix(".py"), source / "robot_components" / "contract.py")
        code = ("import sys; sys.path.insert(0, sys.argv[1]); from robot_components import contract; "
                "assert contract.__file__.startswith(sys.argv[1]), contract.__file__; "
                "print(contract.dumps(contract.build()))")
        built = subprocess.run([sys.executable, "-c", code, str(source)], capture_output=True, text=True)
        if built.returncode:
            raise SystemExit(f"could not build the contract at {ref}:\n{built.stderr}")
        return json.loads(built.stdout)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("command", choices=("write", "check", "diff"))
    parser.add_argument("--against", help="diff: a git ref (tag, sha, branch)")
    arguments = parser.parse_args(argv)
    if arguments.command == "write":
        contract.PATH.write_text(contract.dumps(contract.build()), encoding="utf-8")
        print(f"wrote {contract.PATH.relative_to(ROOT)} ({contract.load()['contract_hash']})")
        return 0
    if arguments.command == "check":
        live, committed = contract.build(), contract.load()
        if live == committed:
            print(f"contract.json is current ({committed['contract_hash']})")
            return 0
        print(f"contract.json is stale: run `uv run python tools/contract.py write`, then add a changes/ fragment")
        for change in contract.diff(committed, live):
            print(f"  {change}")
        return 1
    if not arguments.against:
        parser.error("diff needs --against <ref>")
    changes = contract.diff(at_ref(arguments.against), contract.build())
    for change in changes:
        print(change)
    if not changes:
        print(f"no contract change since {arguments.against}")
    return 1 if any(change.kind == "breaking" for change in changes) else 0


if __name__ == "__main__":
    sys.exit(main())
