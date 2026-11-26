"""Print a note when CI's numpy, scipy or python differ from the local lockfile.

Usage: python version_note.py [lockfile]      (default: env/griplab-win-64.lock.txt)

CI deliberately installs the latest numpy and scipy, while the local conda env is pinned by the
lockfile (OpenSim 4.6 declares numpy 2.4.*, so the local env cannot move to numpy 2.5). This
script reads the locked versions, compares them with the installed ones and says so in the job
log and, when GITHUB_STEP_SUMMARY is set, as a small markdown table.

A difference is only a note: it never fails the job. The script fails (exit 1) only when the
lockfile is missing or does not list numpy, scipy and python. Output is plain ASCII so that it
prints on Windows runners whatever the console code page.
"""
import os
import platform
import re
import sys
from pathlib import Path

PACKAGES = ("python", "numpy", "scipy")
TOLERANCE_NOTE = "Tests tolerate build noise up to 1e-9."
DEFAULT_LOCK = Path(__file__).resolve().parents[2] / "env" / "griplab-win-64.lock.txt"

# A conda URL line in an @EXPLICIT lockfile ends in <name>-<version>-<build>.conda (or .tar.bz2).
_FILE = re.compile(r"^(?P<name>.+)-(?P<version>[^-]+)-(?P<build>[^-]+)\.(?:conda|tar\.bz2)$")


class LockfileError(Exception):
    """The lockfile could not be read or does not list a required package."""


def parse_lock(text: str) -> dict[str, str]:
    """Return {package name: version} for python, numpy, scipy and (if listed) opensim."""
    wanted = set(PACKAGES) | {"opensim"}
    found: dict[str, str] = {}
    for line in text.splitlines():
        line = line.strip()
        if not line or line.startswith("#") or line == "@EXPLICIT":
            continue
        match = _FILE.match(line.rsplit("/", 1)[-1])
        if match and match["name"] in wanted:
            found[match["name"]] = match["version"]
    missing = [name for name in PACKAGES if name not in found]
    if missing:
        raise LockfileError("lockfile does not list: " + ", ".join(missing))
    return found


def installed_versions() -> dict[str, str]:
    import numpy
    import scipy

    return {"python": platform.python_version(), "numpy": numpy.__version__, "scipy": scipy.__version__}


def _minor(version: str) -> str:
    return ".".join(version.split(".")[:2])


def build_note(locked: dict[str, str], installed: dict[str, str]) -> tuple[list[str], str]:
    """Return (console lines, markdown for the step summary)."""
    lines: list[str] = []
    rows = []
    for name in PACKAGES:
        differs = locked[name] != installed[name]
        rows.append((name, installed[name], locked[name], "differs" if differs else "same"))
        if not differs:
            continue
        line = f"NOTE: CI {name} {installed[name]} differs from the local lockfile {name} {locked[name]}"
        if name == "numpy" and "opensim" in locked:
            line += f" (OpenSim {locked['opensim']} pins numpy {_minor(locked['numpy'])}.*)"
        lines.append(line + f". {TOLERANCE_NOTE}")
    if not lines:
        lines.append("OK: CI python, numpy and scipy match the local lockfile.")
    table = ["| package | CI | local lockfile | |", "|---|---|---|---|"]
    table += [f"| {n} | {ci} | {lock} | {state} |" for n, ci, lock, state in rows]
    summary = "### CI versus local lockfile versions\n\n" + "\n".join(table) + "\n\n" + "\n".join(lines) + "\n"
    return lines, summary


def main(argv: list[str]) -> int:
    lock_path = Path(argv[1]) if len(argv) > 1 else DEFAULT_LOCK
    try:
        locked = parse_lock(lock_path.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, LockfileError) as err:
        print(f"::error::version note: cannot use lockfile {lock_path}: {err}")
        return 1
    lines, summary = build_note(locked, installed_versions())
    for line in lines:
        print(line)
    target = os.environ.get("GITHUB_STEP_SUMMARY")
    if target:
        with open(target, "a", encoding="utf-8") as f:
            f.write(summary)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
