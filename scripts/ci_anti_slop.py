"""Fail a pull request that skips its spec or adds low-value code. Standard library only.

Usage: python scripts/ci_anti_slop.py [--base origin/main] [--head HEAD] [--branch NAME]
                                      [--pr-title TEXT] [--base-branch main] [--head-repo OWNER/NAME] [--repo DIR]

It compares the merge base of --base and --head with --head, and reads every file from the head
commit, never from the working tree. Exit codes: 0 clean, 1 problems found (all are listed),
2 git could not answer (an unknown ref, or no merge base), which is never a pass.

Two kinds of rule:

* the pull request adds or updates context/specs/<slug>.md, unless it is a release, a GitHub revert git
  confirms (both from this repository only) or a small fix/chore that touches no protected path; a feature's
  acceptance criteria are named by tests in the same pull request;
* repository-wide size caps on context/, and checks on the lines the diff adds.
"""

from __future__ import annotations

import argparse
import ast
import contextlib
import copy
import functools
import io
import os
import re
import subprocess
import sys
import tokenize
from collections.abc import Callable, Iterable, Iterator, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path, PurePosixPath

LINE_CAPS = {"context/GOAL.md": 80, "context/STATE.md": 100, "context/ARCHITECTURE.md": 120}
REFERENCES = "context/references/"
MAX_REFERENCE_BYTES = 500 * 1024
MAX_REFERENCES_BYTES = 5 * 1024 * 1024
_PATHS_PER_CALL = 100  # keeps the command line short enough for Windows
FAST_TRACK_LINES = 50
FAST_TRACK_FILES = 2
MAX_TYPE_IGNORES = 2
# Only the commits decide: not the working tree (attributes come from the empty tree), replacements or local settings.
_FIXED = ("--no-replace-objects", "--attr-source=4b825dc642cb6eb9a060e54bf8d69288fbee4904",
          "-c", f"core.attributesFile={os.devnull}", "-c", "merge.default=text", "-c", "merge.renormalize=false",
          "-c", "merge.renames=true", "-c", "merge.renameLimit=0", "-c", "merge.directoryRenames=conflict")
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
    # The files that define the checks: loosening one needs a spec too.
    ".github/scripts/**",
    "scripts/ci_anti_slop.py",
    "pyproject.toml",
    "tests/conftest.py",
    "scripts/worktree_setup.py",
    "scripts/worktree_setup.ps1",
    "scripts/worktree_setup.sh",
    "scripts/sandbox_env.py",
    "scripts/sandbox_run.py",
)

_HUNK = re.compile(rb"^@@ -\S+ \+(\d+)(?:,(\d+))? @@")
_SLUG = re.compile(r"[A-Za-z0-9][\w.-]*(?:/[A-Za-z0-9][\w.-]*)*")
_REVERT_BRANCH = re.compile(r"revert-\d+-")
_REVERTED = re.compile(rb"This reverts commit ([0-9a-f]{40})(?![0-9a-f])")
_REPOSITORY = re.compile(r"[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+")  # owner/name
_CRITERION = re.compile(r"\bAC-(\d+)\b")
_CRITERION_IN_NAME = re.compile(r"(?:^|_)ac_?(\d+)(?=_|$)")
_BARE_NOQA = re.compile(r"#\s*(?:(?:ruff|flake8)\s*:\s*)?noqa\b(?!\s*:\s*[A-Z]+\d+)", re.IGNORECASE)
# The rest stops at the next ignore, so that each one on a line is judged on its own.
_TYPE_IGNORE = re.compile(
    r"#\s*(?:type|pyright)\s*:\s*ignore\b\s*(?P<codes>\[[^\]]*\w[^\]]*\])?"
    r"(?P<rest>(?:(?!#\s*(?:type|pyright)\s*:\s*ignore\b).)*)"
)
_PYRIGHT_SETTING = re.compile(r"#\s*pyright\s*:(?!\s*ignore\b)(?!\s*strict\s*$)")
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
_SKIP_MARKS = ("mark.skip", "mark.skipif", "mark.xfail", "unittest.skip")  # without a call, so without a reason
_PYTEST_ASSERTIONS = ("pytest.raises", "pytest.warns", "pytest.deprecated_call", "pytest.fail", "self.fail")

FunctionNode = ast.FunctionDef | ast.AsyncFunctionDef


class GitError(Exception):
    """Git could not answer, so nothing can be said about the change."""

    def __init__(self, message: str, returncode: int | None = None):
        super().__init__(message)
        self.returncode = returncode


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
    from_this_repo: bool
    revert_obstacle: str | None  # why a pull request named as a revert is not one


class Commit:
    """The files of one commit, read through git."""

    def __init__(self, repo: Path, ref: str):
        self._repo = repo
        sha = self.git("rev-parse", "--verify", "--quiet", f"{ref}^{{commit}}", what=ref).decode().strip()
        self._init_tree(sha)

    @classmethod
    def at_sha(cls, repo: Path, sha: str) -> Commit:
        """Build a Commit directly from an already-resolved commit SHA (e.g. merge-base output)."""
        commit = cls.__new__(cls)
        commit._repo = repo
        commit._init_tree(sha)
        return commit

    def _init_tree(self, sha: str) -> None:
        self.sha = sha
        self.sizes: dict[str, int] = {}
        self._blobs: dict[str, bytes] = {}
        self._contents: dict[bytes, bytes] = {}
        for entry in self.git("ls-tree", "-r", "-l", "-z", self.sha).split(b"\0"):
            meta, _, name = entry.partition(b"\t")
            if meta.split()[1:2] == [b"blob"]:
                _, _, self._blobs[os.fsdecode(name)], size = meta.split()
                self.sizes[os.fsdecode(name)] = int(size)

    def git(self, *args: str, what: str = "", stdin: bytes = b"") -> bytes:
        flags = ["--ignore-submodules=none"] if args[0] == "diff" else []  # not for .gitmodules or the config to say
        command = ["git", "-C", str(self._repo), *_FIXED, "--literal-pathspecs", args[0], *flags, *args[1:]]
        env = {**os.environ, "GIT_GRAFT_FILE": os.devnull}
        try:
            done = subprocess.run(command, input=stdin, env=env, capture_output=True, check=False)  # noqa: S603 -- no shell
        except OSError as exc:
            raise GitError(f"cannot run git: {exc}") from exc
        if done.returncode != 0:
            detail = done.stderr.decode(errors="replace").strip()
            message = f"git cannot resolve {what or args[0]}" + (f": {detail}" if detail else "")
            raise GitError(message, done.returncode)
        return done.stdout

    def read(self, paths: Iterable[str]) -> dict[str, bytes]:
        """The contents of the given paths that exist in this commit, cached per blob."""
        found = [path for path in dict.fromkeys(paths) if path in self._blobs]
        missing = list(dict.fromkeys(self._blobs[path] for path in found if self._blobs[path] not in self._contents))
        if missing:
            output = io.BytesIO(self.git("cat-file", "--batch", stdin=b"".join(oid + b"\n" for oid in missing)))
            for oid in missing:
                size = int(output.readline().split()[2])  # "<object> blob <size>"
                self._contents[oid] = output.read(size)
                output.read(1)  # the newline after each blob
        return {path: self._contents[self._blobs[path]] for path in found}

    def changes_since(self, base: str) -> tuple[Change, ...]:
        changes: list[Change] = []
        for entry in self.git("diff", "--numstat", "-z", "--no-renames", "--no-ext-diff", base, self.sha).split(b"\0"):
            if entry:
                added, deleted, name = entry.split(b"\t", 2)
                lines = None if added == b"-" else int(added) + int(deleted)
                changes.append(Change(os.fsdecode(name), lines))
        return tuple(changes)

    def added_lines(self, base: str, paths: Sequence[str]) -> dict[str, set[int]]:
        """For each path (in git's order), its line numbers in this commit that ``base`` does not have.

        --text: a .gitattributes entry must not hide a file by calling it binary.
        """
        options = ("-U0", "--inter-hunk-context=0", "--no-renames", "--no-ext-diff", "--no-textconv", "--no-color")
        added: dict[str, set[int]] = {}
        for start in range(0, len(paths), _PATHS_PER_CALL):
            batch = paths[start : start + _PATHS_PER_CALL]
            patch = self.git("diff", *options, "--text", base, self.sha, "--", *batch)
            files = [hunk_lines(part) for part in re.split(rb"^diff --git ", patch, flags=re.MULTILINE)[1:]]
            if len(files) == len(batch):
                added.update(zip(batch, files, strict=True))
            elif len(batch) == 1:  # a file that replaces a symlink is a deletion and an addition
                added[batch[0]] = set[int]().union(*files)
            else:
                for path in batch:
                    added.update(self.added_lines(base, [path]))
        return added


def hunk_lines(patch: bytes) -> set[int]:
    lines: set[int] = set()
    for line in patch.split(b"\n"):
        if hunk := _HUNK.match(line):
            start, count = int(hunk[1]), int(hunk[2] or 1)
            lines.update(range(start, start + count))
    return lines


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
    return special_kind(pr) if pr.from_this_repo and not pr.revert_obstacle else None


def special_kind(pr: PullRequest) -> str | None:
    """A release or a revert, going by names alone; ``exemption`` asks for more."""
    if pr.branch == "dev" and pr.base_branch == "main":
        return "release from dev to main"
    return "GitHub revert" if is_named_revert(pr.title, pr.branch) else None


def is_named_revert(title: str, branch: str) -> bool:
    return title.startswith('Revert "') and _REVERT_BRANCH.match(branch) is not None


def revert_obstacle(head: Commit, fork_point: str) -> str | None:
    """Why the head is not exactly the revert of the one commit its messages name, or None."""
    named = set(_REVERTED.findall(head.git("log", "--format=%B", f"{fork_point}..{head.sha}")))
    if len(named) != 1:
        return f"its commit messages name {len(named)} reverted commits, not one"
    reverted = named.pop().decode()
    # A listing answers "no" by leaving the commit out, so a failing git still raises.
    history = head.git("rev-list", "--parents", fork_point).decode().splitlines()
    parents = {commit: before for commit, *before in map(str.split, history)}
    if reverted not in parents:
        return f"{reverted} is not an earlier commit of the base branch"
    if not parents[reverted]:
        return f"{reverted} has no parent to go back to"
    try:
        merged = head.git("merge-tree", "--write-tree", f"--merge-base={reverted}", fork_point, parents[reverted][0])
    except GitError as exc:
        if exc.returncode != 1:  # 1 is a conflict; anything else is a git that could not answer
            raise
        return f"reverting {reverted} conflicts with later changes"
    if merged.split()[0] != head.git("rev-parse", f"{head.sha}^{{tree}}").strip():
        return f"the content is not exactly the revert of {reverted}"
    return None


def fast_track_obstacles(pr: PullRequest) -> list[str]:
    """Why the pull request is not a small, safe fix or chore; empty when it is one."""
    obstacles: list[str] = []
    if kind := special_kind(pr):
        obstacles.append(pr.revert_obstacle or f"a {kind} from another repository is not exempt")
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


def spec_path_for(branch: str) -> str | None:
    """Candidate spec path for ``<type>/<slug>``, or None when the slug is missing or invalid."""
    slug = branch.partition("/")[2]
    return f"context/specs/{slug}.md" if _SLUG.fullmatch(slug) else None


def check_spec(
    pr: PullRequest, head: Commit, added: dict[str, set[int]], base_loader: Callable[[], Commit]
) -> tuple[str, list[str]]:
    """(how the spec rule was met, problems)."""
    if reason := exemption(pr):
        return reason, []
    slug = pr.branch.partition("/")[2]
    obstacles = fast_track_obstacles(pr)
    if slug and not obstacles:
        return "fast track", []
    why = "the fast track does not apply: " + "; ".join(obstacles)
    path = spec_path_for(pr.branch)
    if path is None:
        return "", [f"branch {pr.branch!r} must be named <type>/<slug>, with a spec in context/specs/<slug>.md; {why}"]
    if path not in head.sizes:
        return "", [f"{path} is missing, and {why}"]
    if path not in {change.path for change in pr.changes}:
        return "", [f"{path} is not added or modified in this pull request, and {why}"]
    return path, check_spec_file(path, head, added, base_loader, is_feature=pr.branch.startswith("feat/"))


def check_spec_file(
    path: str, head: Commit, added: dict[str, set[int]], base_loader: Callable[[], Commit], *, is_feature: bool
) -> list[str]:
    spec = head.read([path])[path].decode(errors="replace")
    if not spec.strip():
        return [f"{path} is empty"]
    if not is_feature:
        return []
    wanted = {int(number) for number in _CRITERION.findall(spec)}
    if not wanted:
        return [f"{path} lists no AC-# acceptance criterion"]
    covered: set[int] = set()
    assertions = Assertions(head)
    paths = [name for name in added if name.startswith("tests/")]
    before = tree_shapes(base_loader().read(paths).values()) if paths else set[str]()
    for name, source in head.read(paths).items():
        covered |= criteria_named_in(name, source, added[name], assertions, before)
    return [
        f"AC-{n} in {path} is not covered: a criterion counts only when its number is on an added line in the name, "
        "docstring or inner comment of a test that pytest collects from a test_*.py or *_test.py file under tests/, "
        "that asserts something, is not always skipped and has code that no earlier test had, for example "
        f"`def test_ac_{n}_rejects_empty_input()`"
        for n in sorted(wanted - covered)
    ]


def tree_shape(test: FunctionNode) -> str:
    """The test's syntax tree without positions, its own name and bare constants such as the docstring."""
    body = [n for n in test.body if not (isinstance(n, ast.Expr) and isinstance(n.value, ast.Constant))]
    nameless = copy.copy(test)
    nameless.name, nameless.body = "", body
    return ast.dump(nameless)


def tree_shapes(sources: Iterable[bytes]) -> set[str]:
    shapes: set[str] = set()
    for source in sources:
        with contextlib.suppress(SyntaxError, ValueError):  # a base file that does not parse has no tests to compare
            nodes = ast.walk(ast.parse(source))
            shapes |= {tree_shape(n) for n in nodes if isinstance(n, FunctionNode) and n.name.startswith("test")}
    return shapes


def criteria_named_in(path: str, source: bytes, added: set[int], assertions: Assertions, before: set[str]) -> set[int]:
    """Criteria on added lines only: every spec numbers from AC-1, so older tests name the same numbers."""
    name = PurePosixPath(path).name
    if not (name.startswith("test_") or name.endswith("_test.py")):  # pytest's default files; all are .py here
        return set()
    try:
        tree = ast.parse(source)
        comments = {line: text for line, text in comments_in(source) if line in added}
    except (SyntaxError, ValueError, tokenize.TokenError):
        return set()  # a changed file that does not parse is reported by check_added_lines
    module = Module(path, tree)
    if switched_off(tree.body, module) or skips_outright(tree.body, module):
        return set()
    lines = source.decode(errors="replace").splitlines()
    covered: set[int] = set()
    for test in counted_tests(tree.body, module):
        if tree_shape(test) in before:
            continue  # an earlier test, moved, renamed, reformatted or with new words only
        texts = [comments[n] for n in range(test.lineno, (test.end_lineno or test.lineno) + 1) if n in comments]
        if ast.get_docstring(test) is not None:
            doc = test.body[0]
            texts += [lines[n - 1] for n in range(doc.lineno, (doc.end_lineno or doc.lineno) + 1) if n in added]
        numbers = [number for text in texts for number in _CRITERION.findall(text)]
        if test.lineno in added:
            numbers += _CRITERION_IN_NAME.findall(test.name)
        if numbers and assertions.made_by(test, module):
            covered.update(map(int, numbers))
    return covered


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


def collectable_tests(tree: ast.AST, prefix: str = "") -> dict[str, FunctionNode]:
    """Functions pytest could collect, by name (``Class.test_x`` in a class): named test*, and not nested
    inside another function."""
    found: dict[str, FunctionNode] = {}
    for node in ast.iter_child_nodes(tree):
        if not isinstance(node, FunctionNode):
            found |= collectable_tests(node, f"{prefix}{node.name}." if isinstance(node, ast.ClassDef) else prefix)
        elif node.name.startswith("test"):
            found[prefix + node.name] = node
    return found


def dotted_name(node: ast.expr) -> str:
    """``np.testing.assert_allclose`` for that expression; an unnamed base becomes ``?``."""
    if isinstance(node, ast.Attribute):
        return f"{dotted_name(node.value)}.{node.attr}"
    return node.id if isinstance(node, ast.Name) else "?"


class Module:
    """One file's functions and imports, to find out what a name in it refers to."""

    def __init__(self, path: str, tree: ast.AST):
        self.folder = PurePosixPath(path).parent
        self.functions = {node.name: node for node in ast.walk(tree) if isinstance(node, FunctionNode)}
        self._imports: dict[str, str] = {}
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                self._imports.update({name.asname: name.name for name in node.names if name.asname})
            elif isinstance(node, ast.ImportFrom):
                source = self._absolute(node)
                self._imports.update({name.asname or name.name: f"{source}.{name.name}" for name in node.names})

    def _absolute(self, node: ast.ImportFrom) -> str:
        parts = self.folder.parts[: len(self.folder.parts) - node.level + 1] if node.level else ()
        return ".".join((*parts, node.module) if node.module else parts)

    def full_name(self, node: ast.expr) -> str:
        """The dotted name with its import undone: ``later`` is ``pytest.xfail`` if imported as that."""
        first, dot, rest = dotted_name(node).partition(".")
        return self._imports.get(first, first) + dot + rest


def constant_truth(node: ast.expr) -> bool | None:
    """The truth of a literal condition, or None. Unlike ``truth``, this is the value it has when run."""
    if isinstance(node, ast.Constant) and not isinstance(node.value, str):  # pytest evaluates a string condition
        return bool(node.value)
    return None


def assigned(body: list[ast.stmt], name: str) -> list[ast.expr]:
    """The values a module or class body assigns to ``name``; a list or tuple counts as its items."""
    values: list[ast.expr] = []
    for node in body:
        if isinstance(node, ast.Assign | ast.AnnAssign) and node.value is not None:
            targets = node.targets if isinstance(node, ast.Assign) else [node.target]
            if any(isinstance(target, ast.Name) and target.id == name for target in targets):
                values += node.value.elts if isinstance(node.value, ast.List | ast.Tuple) else [node.value]
    return values


def always_skipped(marks: list[ast.expr], module: Module) -> bool:
    """True if one of these decorators or ``pytestmark`` entries means the test never runs."""
    for mark in marks:
        call = mark if isinstance(mark, ast.Call) else None
        name = module.full_name(call.func if call else mark)
        if any(matches(name, known) for known in ("mark.skip", "unittest.skip", "pytest.fixture")):
            return True
        keywords = {k.arg: k.value for k in call.keywords} if call else {}
        conditions = [*call.args, *(value for arg, value in keywords.items() if arg == "condition")] if call else []
        if matches(name, "mark.skipif") or matches(name, "unittest.skipIf"):
            if not conditions or any(constant_truth(condition) for condition in conditions):
                return True
        elif matches(name, "unittest.skipUnless"):
            if conditions and constant_truth(conditions[0]) is False:
                return True
        elif matches(name, "mark.xfail") and "run" in keywords and constant_truth(keywords["run"]) is False:
            return True
    return False


def switched_off(body: list[ast.stmt], module: Module) -> bool:
    """A module or class body that turns its tests off with ``pytestmark`` or ``__test__``."""
    disabled = any(constant_truth(value) is False for value in assigned(body, "__test__"))
    return disabled or always_skipped(assigned(body, "pytestmark"), module)


def skips_outright(body: list[ast.stmt], module: Module) -> bool:
    """A skip call as a plain statement, so that nothing decides whether it runs."""
    calls = (n.value.func for n in body if isinstance(n, ast.Expr) and isinstance(n.value, ast.Call))
    return any(matches(name, "pytest.skip") or name == "self.skipTest" for name in map(module.full_name, calls))


def counted_tests(body: Sequence[ast.AST], module: Module) -> Iterator[FunctionNode]:
    """The tests that can cover a criterion: those pytest collects by its default rules and does not always skip.

    Narrower than ``collectable_tests``, which the honesty checks use so that no test escapes them.
    """
    for node in body:
        if isinstance(node, FunctionNode):
            skipped = always_skipped(node.decorator_list, module) or skips_outright(node.body, module)
            if node.name.startswith("test") and not skipped:
                yield node
        elif isinstance(node, ast.ClassDef):
            constructed = any(isinstance(n, FunctionNode) and n.name in {"__init__", "__new__"} for n in node.body)
            off = always_skipped(node.decorator_list, module) or switched_off(node.body, module)
            if node.name.startswith("Test") and not constructed and not off:
                yield from counted_tests(node.body, module)
        elif isinstance(node, ast.If):
            condition = constant_truth(node.test)
            yield from counted_tests(node.body if condition is not False else [], module)
            yield from counted_tests(node.orelse if condition is not True else [], module)
        else:  # try, with, loops and match, with their handlers and cases
            yield from counted_tests(list(ast.iter_child_nodes(node)), module)


class Assertions:
    """Decides whether a function checks anything, following calls to helpers under tests/."""

    def __init__(self, head: Commit):
        self._head = head
        self._modules: dict[str, Module | None] = {}

    def made_by(self, function: FunctionNode, module: Module, seen: frozenset[FunctionNode] = frozenset()) -> bool:
        calls: list[ast.Call] = []
        for node in ast.walk(function):
            if is_assertion(node, module):
                return True
            if isinstance(node, ast.Call):
                calls.append(node)
        seen |= {function}
        helpers = (self._helper(call, module) for call in calls)
        return any(found and found[0] not in seen and self.made_by(*found, seen) for found in helpers)

    def _helper(self, call: ast.Call, module: Module) -> tuple[FunctionNode, Module] | None:
        """The function a call runs, if it is in the same file or in a module under tests/."""
        owner, _, name = module.full_name(call.func).rpartition(".")
        if owner in {"", "self", "cls"}:
            return (module.functions[name], module) if name in module.functions else None
        relative = PurePosixPath(*owner.split("."))
        for folder in (PurePosixPath(), PurePosixPath("tests"), module.folder):
            found = self._module(f"{folder / relative}.py")
            if found and name in found.functions:
                return found.functions[name], found
        return None

    def _module(self, path: str) -> Module | None:
        if path not in self._modules:
            source = self._head.read([path]).get(path) if path.startswith("tests/") else None
            try:
                self._modules[path] = None if source is None else Module(path, ast.parse(source))
            except (SyntaxError, ValueError):
                self._modules[path] = None
        return self._modules[path]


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


def is_assertion(node: ast.AST, module: Module) -> bool:
    if isinstance(node, ast.Assert):
        return truth(node.test) is not True
    if not isinstance(node, ast.Call):
        return False
    name = module.full_name(node.func)
    if any(matches(name, known) for known in _PYTEST_ASSERTIONS):
        return True
    return name.rpartition(".")[2].lstrip("_").startswith("assert")


def lacks_skip_reason(call: ast.Call, module: Module) -> bool:
    """True for a skip or xfail call without a reason; a reason that is not a literal is accepted."""
    name = module.full_name(call.func)
    known = next((ending for ending in _SKIP_CALLS if matches(name, ending)), None)
    if known is None:
        return False
    reasons = [keyword.value for keyword in call.keywords if keyword.arg in {"reason", "msg"}]
    position = _SKIP_CALLS[known]
    if position is not None:
        reasons += call.args[position : position + 1]
    return not any(not isinstance(r, ast.Constant) or (isinstance(r.value, str) and r.value.strip()) for r in reasons)


def skips_without_reason(tree: ast.AST, module: Module) -> Iterator[ast.expr]:
    called: set[ast.expr] = set()
    for node in ast.walk(tree):  # parents come before children, so a call is seen before its name
        if isinstance(node, ast.Call):
            called.add(node.func)
            if lacks_skip_reason(node, module):
                yield node
        elif (
            isinstance(node, ast.Attribute | ast.Name)
            and node not in called
            and any(matches(module.full_name(node), mark) for mark in _SKIP_MARKS)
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
        if _PYRIGHT_SETTING.search(text):
            problems.append((line, "a pyright comment must not relax the project's rules"))
        for ignore in _TYPE_IGNORE.finditer(text):
            type_ignores += 1
            if not ignore["codes"] or not _REASON.match(ignore["rest"]):
                problems.append((line, "a type ignore must read `type: ignore[code] -- reason`"))
    return problems, type_ignores


def asserting_tests(path: str, source: bytes, assertions: Assertions) -> set[str]:
    try:
        tree = ast.parse(source)
    except (SyntaxError, ValueError):
        return set()
    module = Module(path, tree)
    return {name for name, test in collectable_tests(tree).items() if assertions.made_by(test, module)}


def check_tests(
    tree: ast.AST, module: Module, touches: set[int], assertions: Assertions, asserted_before: set[str]
) -> list[tuple[int, str]]:
    """``asserted_before``: a deleted or commented-out assertion leaves no added line inside its test."""
    problems = [
        (node.lineno, "this assertion can never fail")
        for node in ast.walk(tree)
        if isinstance(node, ast.Assert) and truth(node.test) is True and spans(node, touches)
    ]
    problems += [
        (test.lineno, f"{test.name} has no assertion")
        for name, test in collectable_tests(tree).items()
        if (name in asserted_before or spans(test, touches)) and not assertions.made_by(test, module)
    ]
    return problems


def spans(node: ast.stmt | ast.expr, lines: set[int]) -> bool:
    return not lines.isdisjoint(range(node.lineno, (node.end_lineno or node.lineno) + 1))


def check_added_lines(
    base_loader: Callable[[], Commit], head: Commit, added_lines: dict[str, set[int]]
) -> list[str]:
    problems: list[str] = []
    type_ignores = 0
    assertions = Assertions(head)
    base_assertions: Assertions | None = None
    base_tests: dict[str, bytes] = {}
    if test_paths := [path for path in added_lines if path.startswith("tests/")]:
        base = base_loader()
        base_assertions = Assertions(base)
        base_tests = base.read(test_paths)
    for path, source in head.read(added_lines).items():
        added = added_lines[path]
        try:
            tree = ast.parse(source)
            found, count = check_comments(source, added)
        except (SyntaxError, ValueError, tokenize.TokenError) as exc:
            problems.append(f"{path} does not parse: {exc}")
            continue
        type_ignores += count
        module = Module(path, tree)
        skips = (node for node in skips_without_reason(tree, module) if spans(node, added))
        found += [(node.lineno, "a skip or xfail needs a reason") for node in skips]
        if path.startswith("tests/"):
            if base_assertions is None:
                raise RuntimeError(f"base commit was not loaded for {path}")
            asserted_before = asserting_tests(path, base_tests.get(path, b""), base_assertions)
            found += check_tests(tree, module, added, assertions, asserted_before)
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
    parser.add_argument("--head-repo", default=env.get("PR_HEAD_REPO", ""), help="owner/name the branch lives in")
    parser.add_argument("--repo", type=Path, default=Path())
    return parser.parse_args(argv)


def is_from_this_repo(head_repo: str, env: Mapping[str, str]) -> bool:
    """True only if both are the same owner/name: an unknown source counts as another repository."""
    this_repo = env.get("GITHUB_REPOSITORY", "")
    return _REPOSITORY.fullmatch(this_repo) is not None and head_repo.lower() == this_repo.lower()


def say(text: str) -> None:
    """Print one line, as ASCII so that it prints whatever the console code page."""
    print(text.encode("ascii", "backslashreplace").decode().replace("\n", " "))


def _prefetch_paths(branch: str, added: Mapping[str, set[int]]) -> tuple[str, ...]:
    """Paths `main` will read from `head`, fetched in one `git cat-file` call."""
    spec = spec_path_for(branch)
    return (*LINE_CAPS, *((spec,) if spec is not None else ()), *added)


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    prefix = "::error::" if os.environ.get("GITHUB_ACTIONS") == "true" else "error: "
    try:
        head = Commit(args.repo, args.head)
        fork_point = head.git("merge-base", args.base, head.sha, what=f"a merge base with {args.base}").decode().strip()
        branch = args.branch or head.git("rev-parse", "--abbrev-ref", "HEAD").decode().strip()
        from_this_repo = is_from_this_repo(args.head_repo, os.environ)
        named = from_this_repo and is_named_revert(args.pr_title, branch)  # only then is git asked about a revert
        why = revert_obstacle(head, fork_point) if named else None
        pr = PullRequest(branch, args.base_branch, args.pr_title, head.changes_since(fork_point), from_this_repo, why)
        added = head.added_lines(fork_point, [c.path for c in pr.changes if c.path.endswith(".py")])
        head.read(_prefetch_paths(branch, added))
        base_loader = functools.cache(lambda: Commit.at_sha(args.repo, fork_point))
        spec, problems = check_spec(pr, head, added, base_loader)
        problems += check_context(head)
        problems += check_added_lines(base_loader, head, added)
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
