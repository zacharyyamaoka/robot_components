"""Fail when code changed without a change fragment (versioning/1 §6).

    python tools/check_changes.py                       # against origin/main
    python tools/check_changes.py --base <sha>          # CI on a push: the commit before it

Exit 1 when anything under src/ or cpp/ (python/src/ too) differs from the merge base and no new changes/*.md fragment
is among the differences. A change nobody needs to read about is `changes/<slug>.trivial.md`.

Shared verbatim by every package that follows versioning/1 (package_template); edit it there, not here.
"""

from __future__ import annotations

import argparse
import pathlib
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
CODE = ("src/", "cpp/", "python/src/")


def changed(base: str) -> list[str]:
    merge = subprocess.run(["git", "-C", str(ROOT), "merge-base", base, "HEAD"], capture_output=True, text=True)
    since = merge.stdout.strip() if merge.returncode == 0 else base
    committed = subprocess.run(["git", "-C", str(ROOT), "diff", "--name-only", "--diff-filter=AMDR", since],
                               capture_output=True, text=True, check=True).stdout.split()
    untracked = subprocess.run(["git", "-C", str(ROOT), "ls-files", "--others", "--exclude-standard"],
                               capture_output=True, text=True, check=True).stdout.split()
    return sorted(set(committed) | set(untracked))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--base", default="origin/main", help="the ref to compare with (default origin/main)")
    arguments = parser.parse_args(argv)
    files = changed(arguments.base)
    code = [f for f in files if f.startswith(CODE)]
    added = [f for f in files if f.startswith("changes/") and f.endswith(".md") and f != "changes/README.md"
             and (ROOT / f).exists()]
    if not code:
        print(f"no code changed since {arguments.base}")
        return 0
    if added:
        print(f"{len(code)} code file(s) changed, fragment(s): {', '.join(added)}")
        return 0
    print(f"{len(code)} code file(s) changed since {arguments.base} and no changes/<slug>.<type>.md fragment:",
          *code[:10], sep="\n  ")
    print("add one (type: breaking, added, changed, deprecated, fixed, or trivial); see changes/README.md")
    return 1


if __name__ == "__main__":
    sys.exit(main())
