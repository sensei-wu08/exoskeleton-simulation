"""Fail CI if the test run shrank: too few passed, or too many skipped.

Usage: python check_test_floor.py <pytest.log> [min_passed] [max_skipped]

CI has no OpenSim, so the OpenSim tests skip there. This floor stops a silent drop (a whole
folder not collected, an import error turned into a skip) from looking like a green run.
Reads pytest's own summary line, e.g. ``1204 passed, 110 skipped in 40.12s``.
"""
import re
import sys

MIN_PASSED = 1150
MAX_SKIPPED = 150


def count(summary: str, word: str) -> int:
    match = re.search(rf"(\d+) {word}\b", summary)
    return int(match.group(1)) if match else 0


def main(argv: list[str]) -> int:
    log = argv[1]
    min_passed = int(argv[2]) if len(argv) > 2 else MIN_PASSED
    max_skipped = int(argv[3]) if len(argv) > 3 else MAX_SKIPPED
    with open(log, encoding="utf-8", errors="replace") as f:
        lines = [ln.strip() for ln in f if ln.strip()]
    summary = next((ln for ln in reversed(lines) if re.search(r"\d+ passed", ln)), "")
    passed, skipped = count(summary, "passed"), count(summary, "skipped")
    print(f"summary: {summary or '(no pytest summary line found)'}")
    print(f"floor: passed {passed} (need >= {min_passed}), skipped {skipped} (need <= {max_skipped})")
    problems = []
    if passed < min_passed:
        problems.append(f"only {passed} passed, fewer than {min_passed}")
    if skipped > max_skipped:
        problems.append(f"{skipped} skipped, more than {max_skipped}")
    for problem in problems:
        print(f"::error::test floor: {problem}")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
