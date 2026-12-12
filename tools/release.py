"""Release this package from its pending change fragments (versioning/1 §5).

    python tools/release.py --dry-run          # the bump, the notes and the API check; changes nothing
    python tools/release.py                    # set the version, build CHANGELOG.md, commit `Release X.Y.Z`, tag vX.Y.Z
    python tools/release.py --push             # ... and push main and the tag (opt-in: a v* tag may publish)

1. changes/<slug>.<type>.md fragments -> the bump: the highest type wins (breaking > added|changed|deprecated > fixed;
   under 0.x everything moves one place down; trivial bumps nothing). No fragments: nothing to release, exit 0.
2. API check against tag v<current>: `griffe check` when griffe is available, and `tools/contract.py diff` when the
   repo has one. A breakage with no `breaking` fragment refuses the release, naming what broke.
3. pyproject's [project].version, `towncrier build`, commit `Release X.Y.Z`, annotated tag vX.Y.Z.
4. --push: `git push origin HEAD:main` and the tag. WHY opt-in: where a repo has publish.yml a v* tag uploads to PyPI,
   and a package release is Zach's call.

Shared verbatim by every package that follows versioning/1 (package_template); edit it there, not here.
"""

from __future__ import annotations

import argparse
import importlib.util
import pathlib
import re
import shutil
import subprocess
import sys
import tomllib

ROOT = pathlib.Path(__file__).resolve().parents[1]
CHANGES = ROOT / "changes"
TYPES = ("breaking", "added", "changed", "deprecated", "fixed", "trivial")
# fragment type -> (bump at >= 1.0, bump while 0.x); 0 none, 1 patch, 2 minor, 3 major
BUMP = {"breaking": (3, 2), "added": (2, 1), "changed": (2, 1), "deprecated": (2, 1), "fixed": (1, 1),
        "trivial": (0, 0)}


def git(*args: str, check: bool = True) -> subprocess.CompletedProcess:
    return subprocess.run(["git", "-C", str(ROOT), *args], capture_output=True, text=True, check=check)


def fragments() -> dict[str, list[pathlib.Path]]:
    """Pending fragments by type: changes/<slug>.<type>.md."""
    found: dict[str, list[pathlib.Path]] = {}
    for path in sorted(CHANGES.glob("*.md")):
        parts = path.name.split(".")
        if path.name == "README.md":
            continue
        if len(parts) < 3 or parts[-2] not in TYPES:
            raise SystemExit(f"{path.relative_to(ROOT)}: name it changes/<slug>.<type>.md, type one of {TYPES}")
        found.setdefault(parts[-2], []).append(path)
    return found


def project() -> dict:
    return tomllib.loads((ROOT / "pyproject.toml").read_text(encoding="utf-8"))["project"]


def next_version(current: str, kinds: set[str]) -> str | None:
    major, minor, patch = (int(n) for n in current.split("."))
    level = max((BUMP[kind][0 if major >= 1 else 1] for kind in kinds), default=0)
    if level == 3:
        return f"{major + 1}.0.0"
    if level == 2:
        return f"{major}.{minor + 1}.0"
    if level == 1:
        return f"{major}.{minor}.{patch + 1}"
    return None


def import_name() -> str:
    data = tomllib.loads((ROOT / "pyproject.toml").read_text(encoding="utf-8"))
    packages = data.get("tool", {}).get("hatch", {}).get("build", {}).get("targets", {}).get("wheel", {}).get("packages")
    return pathlib.Path(packages[0]).name if packages else data["project"]["name"].replace("-", "_")


def api_breaks(current: str) -> list[str]:
    """What broke since tag v<current>, by griffe (if available) and tools/contract.py (if the repo has one)."""
    tag = f"v{current}"
    if git("rev-parse", "-q", "--verify", f"refs/tags/{tag}", check=False).returncode:
        print(f"api check: no tag {tag}, skipped")
        return []
    broken: list[str] = []
    griffe = ([sys.executable, "-m", "griffe"] if importlib.util.find_spec("griffe")
              else ["griffe"] if shutil.which("griffe") else None)
    if griffe:
        search = "src" if (ROOT / "src").is_dir() else "."
        result = subprocess.run([*griffe, "check", import_name(), "-a", tag, "-s", search], cwd=ROOT,
                                capture_output=True, text=True)
        broken += [line for line in (result.stdout + result.stderr).splitlines() if line.strip()] if result.returncode \
            else []
        print(f"api check: griffe against {tag}: {'breaks' if result.returncode else 'no breakage'}")
    else:
        print("api check: griffe not installed, skipped (uv pip install griffe to run it)")
    if (ROOT / "tools" / "contract.py").exists():
        result = subprocess.run([sys.executable, str(ROOT / "tools" / "contract.py"), "diff", "--against", tag],
                                cwd=ROOT, capture_output=True, text=True)
        print(f"contract check against {tag}:\n" + "\n".join(f"  {line}" for line in result.stdout.splitlines()))
        if result.returncode == 1:
            broken += [line for line in result.stdout.splitlines() if line.startswith("breaking")]
        elif result.returncode:
            raise SystemExit(f"tools/contract.py diff failed:\n{result.stderr}")
    return broken


def set_version(version: str) -> None:
    path = ROOT / "pyproject.toml"
    text = path.read_text(encoding="utf-8")
    head, sep, rest = text.partition("[project]")
    rest, count = re.subn(r'(?m)^version\s*=\s*"[^"]*"', f'version = "{version}"', rest, count=1)
    if not count:
        raise SystemExit("pyproject.toml: no static [project].version to set")
    path.write_text(head + sep + rest, encoding="utf-8")


def towncrier(*args: str) -> None:
    command = ([sys.executable, "-m", "towncrier"] if importlib.util.find_spec("towncrier")
               else ["uvx", "towncrier"])
    subprocess.run([*command, *args], cwd=ROOT, check=True)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--dry-run", action="store_true", help="print the plan; change nothing")
    parser.add_argument("--push", action="store_true", help="push main and the tag after tagging")
    parser.add_argument("--trailer", action="append", default=[], help="a line appended to the commit message")
    arguments = parser.parse_args(argv)

    sys.stdout.reconfigure(line_buffering=True)  # our lines and towncrier's, in order
    pending = fragments()
    current = project()["version"]
    version = next_version(current, set(pending))
    if version is None:
        print("nothing to release: no pending fragments that bump the version" +
              (f" ({sum(map(len, pending.values()))} trivial)" if pending else ""))
        return 0
    print(f"{project()['name']} {current} -> {version} ({', '.join(f'{len(v)} {k}' for k, v in pending.items())})")
    broken = api_breaks(current)
    if broken and "breaking" not in pending:
        print("refused: the API broke and no changes/<slug>.breaking.md says so:", *broken, sep="\n  ")
        return 1
    if arguments.dry_run:
        towncrier("build", "--draft", "--version", version)
        return 0
    dirty = git("status", "--porcelain", "--", "pyproject.toml", "CHANGELOG.md", "changes").stdout.strip()
    if dirty:
        raise SystemExit(f"commit these first (towncrier removes fragments with git rm):\n{dirty}")
    if git("rev-parse", "-q", "--verify", f"refs/tags/v{version}", check=False).returncode == 0:
        raise SystemExit(f"tag v{version} already exists")
    for path in pending.get("trivial", []):  # WHY: showcontent=false still prints an empty "Trivial" heading
        git("rm", "-q", str(path.relative_to(ROOT)))
    set_version(version)
    towncrier("build", "--yes", "--version", version)
    paths = ["pyproject.toml", "CHANGELOG.md", "changes"]
    if (ROOT / "uv.lock").exists():
        subprocess.run(["uv", "lock", "--project", str(ROOT)], check=True)  # the lock records the root's version
        paths.append("uv.lock")
    git("add", "--", "pyproject.toml", "CHANGELOG.md", *(["uv.lock"] if "uv.lock" in paths else []))
    message = f"Release {version}" + ("\n\n" + "\n".join(arguments.trailer) if arguments.trailer else "")
    git("commit", "-q", "-m", message, "--", *paths)
    notes = (ROOT / "CHANGELOG.md").read_text(encoding="utf-8").split(f"## {version}", 1)[1].split("\n## ", 1)[0]
    git("tag", "-a", f"v{version}", "-m", f"{project()['name']} {version}\n\n## {version}{notes}".rstrip())
    print(f"committed Release {version} ({git('rev-parse', '--short', 'HEAD').stdout.strip()}), tagged v{version}")
    if arguments.push:
        git("push", "origin", "HEAD:main")
        git("push", "origin", f"v{version}")
        print(f"pushed main and v{version}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
