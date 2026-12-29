"""Write the sensitivity report: a thin wrapper around ``griplab.sensitivity.run_report``.

    python scripts/sensitivity_report.py --backend opensim --model PATH --out docs/reports/sensitivity-<date>.md
    python scripts/sensitivity_report.py --backend analytic --out report.md      # no model needed
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").partition("\n")[0])
    parser.add_argument("--backend", choices=("opensim", "analytic"), default="opensim")
    parser.add_argument("--model", type=Path, default=None, help="the .osim model (opensim backend)")
    parser.add_argument(
        "--out",
        type=Path,
        required=True,
        help="the markdown report to write; an existing file at this path is overwritten",
    )
    args = parser.parse_args(argv)
    # after parsing: these load the whole pipeline (SciPy included), which --help does not need
    from griplab.cli import exit_code_for
    from griplab.core.states import GripLabError
    from griplab.sensitivity import run_report

    try:
        run_report(backend=args.backend, out=args.out, model=args.model)
    except GripLabError as exc:
        suffix = "" if exc.field is None else f" (field: {exc.field})"
        print(f"error: {exc.reason.value}: {exc.message}{suffix}", file=sys.stderr)
        return exit_code_for(exc.reason)
    print(f"report written: {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
