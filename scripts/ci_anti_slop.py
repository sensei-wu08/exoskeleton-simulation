"""Fail a pull request that skips its spec or adds low-value code. Standard library only.

Usage: python scripts/ci_anti_slop.py [--base origin/main] [--head HEAD] [--branch NAME]
                                      [--pr-title TEXT] [--base-branch main] [--repo DIR]

It compares the merge base of --base and --head with --head, and reads every file from the head
commit, never from the working tree. Exit codes: 0 clean, 1 problems found (all are listed),
2 git could not answer (an unknown ref, or no merge base), which is never a pass.

Two kinds of rule:

* the pull request needs context/specs/<slug>.md, unless it is a release, a GitHub revert or a
  small fix/chore that touches no protected path; a feature's acceptance criteria need tests;
* repository-wide size caps on context/, and checks on the lines the diff adds.
"""

from __future__ import annotations

import argparse
import ast
import io
import os
import re
import subprocess
import sys
import tokenize
from collections.abc import Iterable, Iterator, Sequence
from dataclasses import dataclass
from pathlib import Path

LINE_CAPS = {"context/GOAL.md": 80, "context/STATE.md": 100, "context/ARCHITECTURE.md": 120}
REFERENCES = "context/references/"
MAX_REFERENCE_BYTES = 500 * 1024
MAX_REFERENCES_BYTES = 5 * 1024 * 1024
FAST_TRACK_LINES = 50
FAST_TRACK_FILES = 2
MAX_TYPE_IGNORES = 2
# A trailing /** covers everything below the folder; any other entry is one exact path.
PROTECTED = (
    "reference/first-case/**",
    "tests/protected/**",
    "tests/golden/**",
    "src/griplab/core/solver1d.py",
    "src/griplab/core/multijoint.py",
    "src/griplab/core/demand.py",
    "src/griplab/core/kinematics.py",
    "src/griplab/osim/**",
    ".github/workflows/**",
)

_HUNK = re.compile(rb"^@@ -\S+ \+(\d+)(?:,(\d+))? @@")
_SLUG = re.compile(r"[A-Za-z0-9][\w.-]*(?:/[A-Za-z0-9][\w.-]*)*")
_REVERT_BRANCH = re.compile(r"revert-\d+-")
_CRITERION = re.compile(r"\bAC-(\d+)\b")
_CRITERION_IN_NAME = re.compile(r"(?:^|_)ac_?(\d+)(?=_|$)")
_BARE_NOQA = re.compile(r"#\s*(?:(?:ruff|flake8)\s*:\s*)?noqa\b(?!\s*:\s*[A-Z]+\d+)", re.IGNORECASE)
_TYPE_IGNORE = re.compile(r"#\s*(?:type|pyright)\s*:\s*ignore\b\s*(?P<codes>\[[^\]]*\w[^\]]*\])?(?P<rest>.*)")
_REASON = re.compile(r"\s*(?:#\s*)?--\s*\S")

# Calls that skip a test, by the end of their dotted name, and where a positional reason goes.
_SKIP_CALLS = {
    "mark.skip": 0,
    "mark.skipif": None,
    "mark.xfail": None,
    "pytest.skip": 0,
    "pytest.xfail": 0,
    "unittest.skip": 0,
    "unittest.skipIf": 1,
    "unittest.skipUnless": 1,
    "self.skipTest": 0,
}
_SKIP_MARKS = ("mark.skip", "mark.skipif", "mark.xfail")
_PYTEST_ASSERTIONS = ("pytest.raises", "pytest.warns", "pytest.deprecated_call", "pytest.fail", "self.fail")

FunctionNode = ast.FunctionDef | ast.AsyncFunctionDef


class GitError(Exception):
    """Git could not answer, so nothing can be said about the change."""


@dataclass(frozen=True)
class Change:
    path: str
    lines: int | None  # additions + deletions; None for a binary file


@dataclass(frozen=True)
class PullRequest:
    branch: str
    base_branch: str
    title: str
    changes: tuple[Change, ...]


class Commit:
    """The files of one commit, read through git."""

    def __init__(self, repo: Path, ref: str):
        self._repo = repo
        self.sha = self.git("rev-parse", "--verify", "--quiet", f"{ref}^{{commit}}", what=ref).decode().strip()
        self.sizes: dict[str, int] = {}
        self._blobs: dict[str, bytes] = {}
        for entry in self.git("ls-tree", "-r", "-l", "-z", self.sha).split(b"\0"):
            meta, _, name = entry.partition(b"\t")
            if meta.split()[1:2] == [b"blob"]:
                _, _, self._blobs[os.fsdecode(name)], size = meta.split()
                self.sizes[os.fsdecode(name)] = int(size)

    def git(self, *args: str, what: str = "", stdin: bytes = b"") -> bytes:
        command = ["git", "-C", str(self._repo), "--literal-pathspecs", *args]
        try:
            done = subprocess.run(command, input=stdin, capture_output=True, check=False)  # noqa: S603 -- no shell
        except OSError as exc:
            raise GitError(f"cannot run git: {exc}") from exc
        if done.returncode != 0:
            detail = done.stderr.decode(errors="replace").strip()
            raise GitError(f"git cannot resolve {what or args[0]}" + (f": {detail}" if detail else ""))
        return done.stdout

    def read(self, paths: Iterable[str]) -> dict[str, bytes]:
        """The contents of the given paths that exist in this commit, in one git call."""
        found = [path for path in paths if path in self._blobs]
        output = io.BytesIO(self.git("cat-file", "--batch", stdin=b"".join(self._blobs[p] + b"\n" for p in found)))
        contents: dict[str, bytes] = {}
        for path in found:
            size = int(output.readline().split()[2])  # "<object> blob <size>"
            contents[path] = output.read(size)
            output.read(1)  # the newline after each blob
        return contents

    def changes_since(self, base: str) -> tuple[Change, ...]:
        changes: list[Change] = []
        for entry in self.git("diff", "--numstat", "-z", "--no-renames", "--no-ext-diff", base, self.sha).split(b"\0"):
            if entry:
                added, deleted, name = entry.split(b"\t", 2)
                lines = None if added == b"-" else int(added) + int(deleted)
                changes.append(Change(os.fsdecode(name), lines))
        return tuple(changes)

    def added_lines(self, base: str, path: str) -> set[int]:
        """Line numbers in this commit's ``path`` that ``base`` does not have.

        --text: a .gitattributes entry must not hide a file by calling it binary.
        """
        options = ("-U0", "--inter-hunk-context=0", "--no-renames", "--no-ext-diff", "--no-textconv", "--no-color")
        added: set[int] = set()
        for line in self.git("diff", *options, "--text", base, self.sha, "--", path).split(b"\n"):
            if hunk := _HUNK.match(line):
                start, count = int(hunk[1]), int(hunk[2] or 1)
                added.update(range(start, start + count))
        return added


# ------------------------------------------------------------------ spec and acceptance criteria


def is_protected(path: str) -> bool:
    """Case-insensitive: on Windows two spellings are the same file."""
    path = path.lower()
    return any(
        path.startswith(entry.removesuffix("**")) if entry.endswith("/**") else path == entry
        for entry in map(str.lower, PROTECTED)
    )


def exemption(pr: PullRequest) -> str | None:
    """Why this pull request needs no spec whatever its size, or None."""
    if not pr.changes:
        return "no changes"
    if pr.branch == "dev" and pr.base_branch == "main":
        return "release from dev to main"
    if pr.title.startswith('Revert "') and _REVERT_BRANCH.match(pr.branch):
        return "GitHub revert"
    return None


def fast_track_obstacles(pr: PullRequest) -> list[str]:
    """Why the pull request is not a small, safe fix or chore; empty when it is one."""
    obstacles: list[str] = []
    if pr.branch.partition("/")[0] not in {"fix", "chore"}:
        obstacles.append("only fix/<slug> and chore/<slug> branches qualify")
    if len(pr.changes) > FAST_TRACK_FILES:
        obstacles.append(f"{len(pr.changes)} changed files (limit {FAST_TRACK_FILES})")
    lines = sum(change.lines or 0 for change in pr.changes)
    if lines > FAST_TRACK_LINES:
        obstacles.append(f"{lines} changed lines (limit {FAST_TRACK_LINES})")
    obstacles += [f"binary file {change.path}" for change in pr.changes if change.lines is None]
    obstacles += [f"protected path {change.path}" for change in pr.changes if is_protected(change.path)]
    return obstacles


def check_spec(pr: PullRequest, head: Commit) -> tuple[str, list[str]]:
    """(how the spec rule was met, problems)."""
    if reason := exemption(pr):
        return reason, []
    slug = pr.branch.partition("/")[2]
    if not _SLUG.fullmatch(slug):
        return "", [f"branch {pr.branch!r} must be named <type>/<slug>, with a spec in context/specs/<slug>.md"]
    obstacles = fast_track_obstacles(pr)
    if not obstacles:
        return "fast track", []
    path = f"context/specs/{slug}.md"
    if path not in head.sizes:
        return "", [f"{path} is missing, and the fast track does not apply: " + "; ".join(obstacles)]
    return path, check_spec_file(path, head, is_feature=pr.branch.startswith("feat/"))


def check_spec_file(path: str, head: Commit, *, is_feature: bool) -> list[str]:
    spec = head.read([path])[path].decode(errors="replace")
    if not spec.strip():
        return [f"{path} is empty"]
    if not is_feature:
        return []
    wanted = {int(number) for number in _CRITERION.findall(spec)}
    if not wanted:
        return [f"{path} lists no AC-# acceptance criterion"]
    covered: set[int] = set()
    tests = [name for name in head.sizes if name.startswith("tests/") and name.endswith(".py")]
    for source in head.read(tests).values():
        covered |= criteria_named_in(source)
    return [f"AC-{n} in {path} is not named by any test (name, docstring or comment)" for n in sorted(wanted - covered)]


def criteria_named_in(source: bytes) -> set[int]:
    try:
        tree, comments = ast.parse(source), list(comments_in(source))
    except (SyntaxError, ValueError, tokenize.TokenError):
        return set()  # a changed file that does not parse is reported by check_added_lines
    texts = [text for _, text in comments]
    numbers: list[str] = []
    for test in test_functions(tree):
        numbers += _CRITERION_IN_NAME.findall(test.name)
        texts.append(ast.get_docstring(test) or "")
    for text in texts:
        numbers += _CRITERION.findall(text)
    return {int(number) for number in numbers}


# ------------------------------------------------------------------ repository-wide caps


def check_context(head: Commit) -> list[str]:
    problems: list[str] = []
    contents = head.read(LINE_CAPS)
    for path, cap in LINE_CAPS.items():
        if path not in contents:
            problems.append(f"{path} is missing")
            continue
        count = len(contents[path].splitlines())
        if count > cap:
            problems.append(f"{path} has {count} lines (limit {cap})")
    references = {path: size for path, size in head.sizes.items() if path.startswith(REFERENCES)}
    problems += [
        f"{path} is {size} bytes (limit {MAX_REFERENCE_BYTES})"
        for path, size in references.items()
        if size > MAX_REFERENCE_BYTES
    ]
    total = sum(references.values())
    if total > MAX_REFERENCES_BYTES:
        problems.append(f"{REFERENCES} holds {total} bytes (limit {MAX_REFERENCES_BYTES})")
    return problems


# ------------------------------------------------------------------ added lines


def comments_in(source: bytes) -> Iterator[tuple[int, str]]:
    """(line, text) of each comment; text inside a string literal is not a comment."""
    for token in tokenize.tokenize(io.BytesIO(source).readline):
        if token.type == tokenize.COMMENT:
            yield token.start[0], token.string


def test_functions(tree: ast.AST) -> Iterator[FunctionNode]:
    """Functions pytest could collect: named test*, and not nested inside another function."""
    for node in ast.iter_child_nodes(tree):
        if not isinstance(node, FunctionNode):
            yield from test_functions(node)
        elif node.name.startswith("test"):
            yield node


def dotted_name(node: ast.expr) -> str:
    """``np.testing.assert_allclose`` for that expression; an unnamed base becomes ``?``."""
    if isinstance(node, ast.Attribute):
        return f"{dotted_name(node.value)}.{node.attr}"
    return node.id if isinstance(node, ast.Name) else "?"


def matches(name: str, ending: str) -> bool:
    return name == ending or name.endswith("." + ending)


def truth(node: ast.expr) -> bool | None:
    """The truth value an expression has whatever the code under test does, or None."""
    match node:
        case ast.Constant(value=value):
            return bool(value)
        case ast.Tuple(elts=[_, *_]) | ast.List(elts=[_, *_]):
            return True
        case ast.UnaryOp(op=ast.Not(), operand=operand):
            inner = truth(operand)
            return None if inner is None else not inner
        case ast.BoolOp(op=ast.Or(), values=values) if any(truth(value) for value in values):
            return True
        case ast.Compare(left=ast.Constant(), comparators=others) if all(isinstance(n, ast.Constant) for n in others):
            return True  # comparing literals with literals tests nothing
        case _:
            return None


def is_assertion(node: ast.AST) -> bool:
    if isinstance(node, ast.Assert):
        return truth(node.test) is not True
    if not isinstance(node, ast.Call):
        return False
    name = dotted_name(node.func)
    if any(matches(name, known) for known in _PYTEST_ASSERTIONS):
        return True
    return name.rpartition(".")[2].lstrip("_").startswith("assert")


def lacks_skip_reason(call: ast.Call) -> bool:
    """True for a skip or xfail call without a reason; a reason that is not a literal is accepted."""
    name = dotted_name(call.func)
    known = next((ending for ending in _SKIP_CALLS if matches(name, ending)), None)
    if known is None:
        return False
    reasons = [keyword.value for keyword in call.keywords if keyword.arg in {"reason", "msg"}]
    position = _SKIP_CALLS[known]
    if position is not None:
        reasons += call.args[position : position + 1]
    return not any(not isinstance(r, ast.Constant) or (isinstance(r.value, str) and r.value.strip()) for r in reasons)


def skips_without_reason(tree: ast.AST) -> Iterator[ast.expr]:
    called: set[ast.expr] = set()
    for node in ast.walk(tree):  # parents come before children, so a call is seen before its name
        if isinstance(node, ast.Call):
            called.add(node.func)
            if lacks_skip_reason(node):
                yield node
        elif (
            isinstance(node, ast.Attribute)
            and node not in called
            and any(matches(dotted_name(node), mark) for mark in _SKIP_MARKS)
        ):
            yield node


def check_comments(source: bytes, added: set[int]) -> tuple[list[tuple[int, str]], int]:
    """(problems by line, number of added type ignores)."""
    problems: list[tuple[int, str]] = []
    type_ignores = 0
    for line, text in comments_in(source):
        if line not in added:
            continue
        if _BARE_NOQA.search(text):
            problems.append((line, "a noqa comment must name its rule codes"))
        for ignore in _TYPE_IGNORE.finditer(text):
            type_ignores += 1
            if not ignore["codes"] or not _REASON.match(ignore["rest"]):
                problems.append((line, "a type ignore must read `type: ignore[code] -- reason`"))
    return problems, type_ignores


def check_tests(tree: ast.AST, touches: set[int]) -> list[tuple[int, str]]:
    problems = [
        (node.lineno, "this assertion can never fail")
        for node in ast.walk(tree)
        if isinstance(node, ast.Assert) and truth(node.test) is True and spans(node, touches)
    ]
    problems += [
        (test.lineno, f"{test.name} has no assertion")
        for test in test_functions(tree)
        if test.lineno in touches and not any(is_assertion(node) for node in ast.walk(test))
    ]
    return problems


def spans(node: ast.stmt | ast.expr, lines: set[int]) -> bool:
    return not lines.isdisjoint(range(node.lineno, (node.end_lineno or node.lineno) + 1))


def check_added_lines(pr: PullRequest, base: str, head: Commit) -> list[str]:
    problems: list[str] = []
    type_ignores = 0
    for path, source in head.read(change.path for change in pr.changes if change.path.endswith(".py")).items():
        added = head.added_lines(base, path)
        try:
            tree = ast.parse(source)
            found, count = check_comments(source, added)
        except (SyntaxError, ValueError, tokenize.TokenError) as exc:
            problems.append(f"{path} does not parse: {exc}")
            continue
        type_ignores += count
        found += [
            (node.lineno, "a skip or xfail needs a reason") for node in skips_without_reason(tree) if spans(node, added)
        ]
        if path.startswith("tests/"):
            found += check_tests(tree, added)
        problems += [f"{path}:{line}: {message}" for line, message in sorted(found)]
    if type_ignores > MAX_TYPE_IGNORES:
        problems.append(f"{type_ignores} added type ignores (limit {MAX_TYPE_IGNORES})")
    return problems


# ------------------------------------------------------------------ entry point


def parse_args(argv: Sequence[str] | None) -> argparse.Namespace:
    env = os.environ
    parser = argparse.ArgumentParser(description="Check a pull request's spec, size caps and added lines.")
    parser.add_argument("--base", default="origin/main")
    parser.add_argument("--head", default="HEAD")
    parser.add_argument("--branch", default=env.get("GITHUB_HEAD_REF"), help="default: the current branch")
    parser.add_argument("--pr-title", default=env.get("PR_TITLE", ""))
    parser.add_argument("--base-branch", default=env.get("GITHUB_BASE_REF") or "main")
    parser.add_argument("--repo", type=Path, default=Path())
    return parser.parse_args(argv)


def say(text: str) -> None:
    """Print one line, as ASCII so that it prints whatever the console code page."""
    print(text.encode("ascii", "backslashreplace").decode().replace("\n", " "))


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    prefix = "::error::" if os.environ.get("GITHUB_ACTIONS") == "true" else "error: "
    try:
        head = Commit(args.repo, args.head)
        fork_point = head.git("merge-base", args.base, head.sha, what=f"a merge base with {args.base}").decode().strip()
        branch = args.branch or head.git("rev-parse", "--abbrev-ref", "HEAD").decode().strip()
        pr = PullRequest(branch, args.base_branch, args.pr_title, head.changes_since(fork_point))
        spec, problems = check_spec(pr, head)
        problems += check_context(head)
        problems += check_added_lines(pr, fork_point, head)
    except GitError as exc:
        say(f"{prefix}anti-slop: {exc}")
        return 2
    for problem in problems:
        say(f"{prefix}{problem}")
    if problems:
        return 1
    say(f"OK: anti-slop checks passed for {branch} ({len(pr.changes)} changed files; spec rule: {spec})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
