"""scripts/ci_anti_slop.py, run against real temporary git repositories."""
import hashlib
import os
import re
import subprocess
import sys
import zlib
from pathlib import Path

import pytest

SCRIPTS = Path(__file__).resolve().parent.parent / "scripts"
sys.path.insert(0, str(SCRIPTS))

import ci_anti_slop  # noqa: E402

SPEC = "# Spec\n\n- AC-1: it works\n"
GOOD_TEST = "def test_ac_1_works():\n    assert 1 + 1 == int('2')\n"


BASE_FILES = {
    "context/GOAL.md": "goal\n", "context/STATE.md": "state\n", "context/ARCHITECTURE.md": "arch\n",
    "src/a.py": "x = 1\n",
    "tests/test_old.py": "import pytest\n\n\ndef test_old():\n    pass  # noqa\n",
    "reference/first-case/r.json": "{}\n",
    "src/griplab/core/demand.py": "y = 1\n",
    # An earlier change that was merged with its spec and its tests.
    "context/specs/shipped.md": "- AC-1: a\n- AC-2: b\n- AC-3: c\n",
    "tests/test_shipped.py": "def test_ac_1_a():\n    '''Covers AC-2.'''\n    assert f()  # AC-3\n",
    "tests/test_kept.py": (
        "def ok(x):\n    assert x\n\n\n"
        "def test_two():\n    y = f()\n    assert y\n    assert y > 1\n\n\n"
        "def test_helped():\n    ok(f())\n\n\n"
        "def test_smoke():\n    f()\n\n\n"
        "class TestA:\n    def test_m(self):\n        f()\n\n\n"
        "class TestB:\n    def test_m(self):\n        y = f()\n        assert y == 3\n"
    ),
    "tests/fixtures/helpers.py": (
        "def check(x):\n    _inner(x)\n\n\ndef _inner(x):\n    assert x\n\n\ndef quiet(x):\n    return x\n"
    ),
}


def _git(repo: Path, *args: str, env: dict | None = None) -> None:
    subprocess.run(["git", *args], cwd=repo, env=env, capture_output=True, check=True)


class Executable(bytes):
    """File contents to commit with mode 100755."""


class Repo:
    """A real git repository whose commits are written straight into ``.git``: no process per commit.

    The loose objects and branch files are the ones ``git fast-import`` would make, so every commit
    has the same ID. Only ``init`` and ``checkout`` run git.
    """

    def __init__(self, path: Path):
        self.path = path
        self.current = "main"
        self._branches: dict[str, tuple[str, dict[str, bytes]]] = {}  # name -> (commit ID, path -> mode and blob ID)
        formats = {"GIT_DEFAULT_HASH": "sha1", "GIT_DEFAULT_REF_FORMAT": "files"}  # what _commit writes
        _git(path, "init", "-q", "-b", "main", "--template=", env={**os.environ, **formats})
        with (path / ".git" / "config").open("a") as config:
            config.write("[core]\n\tignorecase = false\n")  # keep the case of every path as written
        self.branch("main", BASE_FILES, start=None)

    def branch(self, name: str, files: dict, start: str | None = "main", message: str = "", merge: str = "") -> None:
        """Create or reset branch ``name`` at ``start`` (None: no parent) and commit ``files`` on it."""
        self.current = name
        self._commit(files, start, message, merge)

    def commit(self, files: dict) -> None:
        self._commit(files, self.current)

    def sha(self, name: str) -> str:
        return self._branches[name][0]

    def _commit(self, files: dict, parent: str | None, message: str = "", merge: str = "") -> None:
        """Bytes are kept as they are; None deletes the file; a number is a submodule at that commit."""
        parent_id, blobs = self._branches[parent] if parent else (None, {})
        blobs = dict(blobs)
        for name, content in files.items():
            if content is None:
                del blobs[name]
            elif isinstance(content, int):
                blobs[name] = (b"160000", bytes([content]) * 20)
            else:
                mode = b"100755" if isinstance(content, Executable) else b"100644"
                data = content if isinstance(content, bytes) else content.encode("utf-8")
                blobs[name] = (mode, self._object(b"blob", data))
        who = "t <t@example.invalid> 0 +0000"
        lines = [f"tree {self._tree(blobs).hex()}", *([f"parent {parent_id}"] if parent_id else [])]
        lines += [f"parent {self.sha(merge)}"] if merge else []
        lines += [f"author {who}", f"committer {who}", "", message]
        commit_id = self._object(b"commit", "\n".join(lines).encode()).hex()
        ref = self.path / ".git" / "refs" / "heads" / self.current
        ref.parent.mkdir(parents=True, exist_ok=True)
        ref.write_bytes(f"{commit_id}\n".encode())
        self._branches[self.current] = (commit_id, blobs)

    def _tree(self, blobs: dict[str, bytes]) -> bytes:
        entries: dict[str, bytes] = {}
        folders: dict[str, dict[str, bytes]] = {}
        for name, blob in blobs.items():
            head, slash, rest = name.partition("/")
            if slash:
                folders.setdefault(head, {})[rest] = blob
            else:
                entries[head] = blob[0] + b" " + head.encode() + b"\0" + blob[1]
        assert not entries.keys() & folders.keys(), "a path cannot be both a file and a folder"
        for folder, inside in folders.items():
            entries[folder + "/"] = b"40000 " + folder.encode() + b"\0" + self._tree(inside)
        # git orders the entries by name, a folder as if its name ended in "/"
        return self._object(b"tree", b"".join(entries[key] for key in sorted(entries, key=str.encode)))

    def _object(self, kind: bytes, data: bytes) -> bytes:
        """Store one loose object and return its binary ID."""
        raw = kind + b" %d\0" % len(data) + data
        digest = hashlib.sha1(raw, usedforsecurity=False).digest()
        path = self.path / ".git" / "objects" / digest.hex()[:2] / digest.hex()[2:]
        if not path.exists():
            path.parent.mkdir(exist_ok=True)
            path.write_bytes(zlib.compress(raw, 1))
        return digest

    def checkout(self) -> None:
        _git(self.path, "checkout", "-q", "-f", self.current)

    def flagged(self, capsys, folder: str, cases: list) -> dict:
        """Commit each case as its own file and return {case number: its reported lines}."""
        files = {f"{folder}/case_{i}.py": case for i, case in enumerate(cases)}
        self.branch("chore/cases", {**files, "context/specs/cases.md": "# Cases\n"})
        code = self.check()
        found: dict = {}
        for path, line in re.findall(r"^error: (\S+?):(\d+): ", capsys.readouterr().out, re.MULTILINE):
            found.setdefault(list(files).index(path), []).append(int(line))
        assert code == (1 if found else 0)
        return found

    def check(self, *args: str) -> int:
        """Check the current branch; a repeated option in ``args`` overrides the default."""
        defaults = ["--repo", str(self.path), "--base", "main", "--head", self.current, "--branch", self.current]
        return ci_anti_slop.main([*defaults, *args])


@pytest.fixture(scope="session")
def _shared_repo(tmp_path_factory):
    return Repo(tmp_path_factory.mktemp("anti-slop"))


@pytest.fixture
def repo(_shared_repo, monkeypatch):
    """Shared: each test recreates its branch from ``main``, and nothing is checked out."""
    for name in ("GITHUB_HEAD_REF", "GITHUB_BASE_REF", "GITHUB_ACTIONS", "GITHUB_REPOSITORY", "PR_HEAD_REPO", "PR_TITLE"):
        monkeypatch.delenv(name, raising=False)
    _shared_repo.current = "main"
    return _shared_repo


@pytest.fixture
def own_repo(repo, tmp_path):
    """A private repository, for tests that need a checkout."""
    return Repo(tmp_path)


# ------------------------------------------------------------------ spec and fast track


def test_small_fix_needs_no_spec(repo, capsys):
    repo.branch("fix/typo", {"src/a.py": "x = 2\n"})
    assert repo.check() == 0
    assert "fast track" in capsys.readouterr().out


@pytest.mark.parametrize(("lines", "code"), [(49, 0), (50, 1)])
def test_fast_track_counts_additions_and_deletions_up_to_50(repo, capsys, lines, code):
    # One line of src/a.py is deleted, so 49 added lines make exactly 50 changed lines.
    repo.branch("chore/size", {"src/a.py": "x = 2\n" * lines})
    assert repo.check() == code
    assert ("51 changed lines" in capsys.readouterr().out) is (code == 1)


def test_fast_track_allows_two_files_but_not_three(repo, capsys):
    repo.branch("fix/files", {"a.txt": "1\n", "b.txt": "1\n"})
    assert repo.check() == 0
    repo.commit({"c.txt": "1\n"})
    assert repo.check() == 1
    assert "3 changed files" in capsys.readouterr().out


def test_fast_track_never_covers_a_protected_path(repo, capsys):
    protected = [
        "reference/first-case/r.json", "tests/protected/test_x.py", "tests/golden/a.txt",
        "src/griplab/core/demand.py", "src/griplab/osim/deep/x.py", ".github/workflows/ci.yml",
        ".github/scripts/check_test_floor.py",
        "scripts/ci_anti_slop.py", "pyproject.toml", "tests/conftest.py",  # the files that define the checks
        "SRC/Griplab/OSIM/y.py",
    ]
    repo.branch("fix/sneaky", {**dict.fromkeys(protected, "z = 1\n"), "tests/test_free.py": "z = 1\n"})
    assert repo.check() == 1
    out = capsys.readouterr().out
    assert all(f"protected path {path}" in out for path in protected)
    assert "protected path tests/test_free.py" not in out


@pytest.mark.parametrize("name", [
    "worktree_setup.py", "worktree_setup.ps1", "worktree_setup.sh", "sandbox_env.py", "sandbox_run.py",
])
def test_a_small_fix_to_a_sandbox_or_worktree_script_needs_a_spec(repo, capsys, name):
    for path in (f"scripts/{name}", f"Scripts/{name.upper()}"):
        repo.branch("fix/script", {path: "z = 1\n"})
        assert repo.check() == 1
        assert f"protected path {path}" in capsys.readouterr().out


def test_the_architecture_map_lists_the_same_protected_paths():
    text = (SCRIPTS.parent / "context" / "ARCHITECTURE.md").read_text(encoding="utf-8")
    bullets = re.findall(r"^- .*", text.split("## Protected and high-risk paths")[1].split("\n## ")[0], re.MULTILINE)
    listed = set()
    for entry in re.findall(r"`([^`]+)`", "".join(bullets)):
        start, _, rest = entry.partition("{")
        names, _, end = rest.partition("}")
        listed |= {start + name + end for name in names.split(",") if not entry.endswith("/")}
    assert listed == set(ci_anti_slop.PROTECTED)


def test_one_protected_path_is_enough_to_need_a_spec(repo):
    repo.branch("fix/sneaky", {"src/griplab/core/demand.py": "z = 1\n"})
    assert repo.check() == 1


def test_moving_a_protected_file_away_is_still_a_protected_change(repo, capsys):
    repo.branch("fix/move", {"src/griplab/core/demand.py": None, "src/moved.py": "y = 1\n"})
    assert repo.check() == 1
    assert "src/griplab/core/demand.py" in capsys.readouterr().out


def test_a_binary_file_is_over_the_fast_track_limit(repo, capsys):
    repo.branch("fix/blob", {"blob.bin": b"\x00\x01"})
    assert repo.check() == 1
    assert "binary" in capsys.readouterr().out


def test_a_large_chore_passes_with_its_own_spec(repo):
    repo.branch("chore/big", {"a.txt": "1\n" * 200, "context/specs/big.md": "# Big\n"})
    assert repo.check() == 0


def test_an_empty_spec_does_not_count(repo, capsys):
    repo.branch("chore/big", {"a.txt": "1\n" * 200, "context/specs/big.md": " \n"})
    assert repo.check() == 1
    assert "context/specs/big.md is empty" in capsys.readouterr().out


def test_a_spec_left_from_an_earlier_change_does_not_count_until_it_is_updated(repo, capsys):
    repo.branch("fix/shipped", {"src/griplab/core/demand.py": "y = 2\n"})
    assert repo.check() == 1
    assert "context/specs/shipped.md is not added or modified" in capsys.readouterr().out
    repo.commit({"context/specs/shipped.md": "# A new fix\n"})
    assert repo.check() == 0


@pytest.mark.parametrize("branch", ["docs/words", "refactor/x", "nofolder"])
def test_any_other_branch_needs_a_spec_however_small(repo, capsys, branch):
    repo.branch(branch, {"a.txt": "1\n"})
    assert repo.check() == 1
    assert "spec" in capsys.readouterr().out


def test_the_template_is_never_a_spec(repo):
    repo.branch("feat/_template", {"context/specs/_template.md": SPEC, "tests/test_n.py": GOOD_TEST})
    assert repo.check() == 1


def test_an_uncommitted_spec_does_not_count(own_repo):
    own_repo.branch("docs/words", {"a.txt": "1\n"})
    own_repo.checkout()
    spec = own_repo.path / "context" / "specs" / "words.md"
    spec.write_text("# Words\n")
    assert own_repo.check() == 1


OURS = ("--head-repo", "owner/Repo")
TITLE = ("--pr-title", 'Revert "feat: x"')
BIG = "1\n" * 200
UNDO = {"a.txt": None, "src/a.py": "x = 1\n"}  # takes back the commit _trunk makes


@pytest.fixture
def ours(repo, monkeypatch):
    monkeypatch.setenv("GITHUB_REPOSITORY", "Owner/repo")
    return repo


def _trunk(repo) -> str:  # main and one commit, on a branch of its own
    repo.branch("trunk", {"a.txt": BIG, "src/a.py": "x = 2\n"})
    return repo.sha("trunk")


def _reverts(*commits: str) -> str:
    return 'Revert "feat: x"\n\n' + "".join(f"This reverts commit {sha}.\n" for sha in commits)


def _check_revert(repo, files: dict, message: str) -> int:
    repo.branch("revert-12-feat/x", files, start="trunk", message=message)
    return repo.check("--base", "trunk", *TITLE, *OURS)


def test_release_from_dev_to_main_needs_no_spec_but_dev_elsewhere_does(ours):
    ours.branch("dev", {"a.txt": BIG})
    assert ours.check("--base-branch", "main", *OURS) == 0
    assert ours.check("--base-branch", "release", *OURS) == 1


@pytest.mark.parametrize(("branch", "title", "code"), [
    ("revert-12-feat/x", 'Revert "feat: x"', 0),
    ("feat/x", 'Revert "feat: x"', 1),
    ("revert-12-feat/x", "Something else", 1),
])
def test_a_revert_needs_both_the_github_title_and_branch(ours, branch, title, code):
    commit = _trunk(ours)
    ours.branch(branch, UNDO, start="trunk", message=_reverts(commit))
    assert ours.check("--base", "trunk", "--pr-title", title, *OURS) == code


@pytest.mark.parametrize(("branch", "title"), [("dev", ""), ("revert-12-feat/x", 'Revert "feat: x"')])
def test_a_fork_cannot_use_the_release_and_revert_exemptions(repo, capsys, monkeypatch, branch, title):
    commit = _trunk(repo)
    repo.branch(branch, UNDO, start="trunk", message=_reverts(commit))
    options = ("--base", "trunk", "--pr-title", title)
    assert repo.check(*options) == 1
    assert repo.check(*options, *OURS) == 1
    monkeypatch.setenv("GITHUB_REPOSITORY", "Owner/repo")
    assert repo.check(*options) == 1
    assert repo.check(*options, "--head-repo", "someone/fork") == 1
    assert "another repository" in capsys.readouterr().out
    assert repo.check(*options, "--head-repo", "owner/repo") == 0
    monkeypatch.setenv("PR_HEAD_REPO", "owner/repo")
    monkeypatch.setenv("GITHUB_ACTIONS", "true")
    assert repo.check(*options) == 0
    for name in (" ", " / ", "owner", "owner/", "a/b/c"):  # not owner/name, so no name at all
        monkeypatch.setenv("GITHUB_REPOSITORY", name)
        assert repo.check(*options, "--head-repo", name) == 1


def test_in_actions_an_unknown_head_repository_gets_no_exemption(repo, monkeypatch):
    repo.branch("dev", {"a.txt": "1\n" * 200})
    monkeypatch.setenv("GITHUB_ACTIONS", "true")
    assert repo.check() == 1


def test_branch_and_title_come_from_the_actions_environment(ours, monkeypatch):
    commit = _trunk(ours)
    ours.branch("detached-name", UNDO, start="trunk", message=_reverts(commit))
    monkeypatch.setenv("GITHUB_HEAD_REF", "revert-3-x")
    monkeypatch.setenv("PR_TITLE", 'Revert "x"')
    monkeypatch.setenv("PR_HEAD_REPO", "owner/repo")
    assert ci_anti_slop.main(["--repo", str(ours.path), "--base", "trunk", "--head", "detached-name"]) == 0


@pytest.mark.parametrize(("files", "message", "why"), [
    ({"b.txt": BIG}, "{c}", "is not exactly the"), ({**UNDO, "src/a.py": "x = 1\nz = 1\n"}, "{c}", "is not exactly the"),
    ({**UNDO, "b.txt": "1\n"}, "{c}", "is not exactly the"), ({"a.txt": None}, "{c}", "is not exactly the"),
    (UNDO, "", "name 0 reverted"), (UNDO, "{c} {other}", "name 2 reverted"), (UNDO, "{other}", "not an earlier commit"),
])
def test_only_the_exact_revert_is_exempt(ours, capsys, files, message, why):
    names = {"c": _trunk(ours), "other": "0" * 40}
    assert _check_revert(ours, files, _reverts(*message.format(**names).split())) == 1
    assert why in capsys.readouterr().out


def test_a_history_that_cannot_give_the_revert_is_not_exempt(ours, capsys):
    ours.branch("side", {"context/GOAL.md": "new\n"})
    ours.branch("trunk", {"context/GOAL.md": "new\n", "a.txt": BIG})  # the same change, landed apart
    # git would compute exactly this tree from "side", so only the ancestry says no.
    assert _check_revert(ours, {"context/GOAL.md": "goal\n"}, _reverts(ours.sha("side"))) == 1
    assert "is not an earlier commit" in capsys.readouterr().out
    first = ci_anti_slop.Commit(ours.path, "main").git("rev-list", "--max-parents=0", "main").decode().strip()
    assert _check_revert(ours, {"src/a.py": None}, _reverts(first)) == 1
    assert "has no parent" in capsys.readouterr().out
    commit = _trunk(ours)
    ours.commit({"src/a.py": "x = 3\n"})
    assert _check_revert(ours, UNDO, _reverts(commit)) == 1  # the conflict is resolved by hand
    assert "conflicts" in capsys.readouterr().out


def test_a_git_that_cannot_merge_is_exit_2(ours, monkeypatch):  # it has not said "no"
    commit = _trunk(ours)
    run = subprocess.run
    monkeypatch.setattr(ci_anti_slop.subprocess, "run", lambda command, **options: run(
        ["git", "merge-tree", "--no-such-option"] if "merge-tree" in command else command, **options))
    assert _check_revert(ours, UNDO, _reverts(commit)) == 2


def test_a_clean_revert_is_exempt_now_later_and_in_the_test_merge(ours):
    before = {"src/griplab/core/demand.py": "y = 1\n", "blob.bin": b"\0old", "run.sh": "run\n"}
    ours.branch("trunk", before)
    ours.commit({"src/griplab/core/demand.py": "y = 2\n", "blob.bin": b"\0new", "run.sh": Executable(b"run\n")})
    message = _reverts(ours.sha("trunk"))
    assert _check_revert(ours, before, message) == 0  # the newest commit
    ours.commit({"b.txt": "later\n"})
    assert _check_revert(ours, before, message) == 0  # an older one, with a later change beside it
    ours.branch("trunk", {"c.txt": "later\n"}, start="trunk")  # the base moves on, then GitHub merges
    ours.branch("test-merge", before, start="trunk", merge="revert-12-feat/x", message="Merge x into y")
    assert ours.check("--base", "trunk", "--branch", "revert-12-feat/x", *TITLE, *OURS) == 0
    ours.branch("topic", {"a.txt": BIG})  # a merge commit is taken back against its first parent
    ours.branch("trunk", {"a.txt": BIG}, merge="topic")
    message = f"This reverts commit {ours.sha('trunk')}, reversing\nchanges made to X."
    assert _check_revert(ours, {"a.txt": None}, message) == 0


def _append(repo, files: dict) -> None:
    for name, text in files.items():
        (repo.path / name).parent.mkdir(exist_ok=True)
        with (repo.path / name).open("a", newline="") as file:
            file.write(text)


LINES = "".join(f"line {n}\n" for n in range(20))
MORE, TOP, UNION = LINES + "more\n", "top\n" + LINES, "*.py merge=union\n"
# (the parent of C, what C changes, what came later, what the pull request changes, the right exit code)
CONFLICT = ({"a.py": "x = 1\n"}, {"a.py": "x = 2\n"}, {"a.py": "x = 3\n"}, {"a.py": "x = 3\nx = 1\n"}, 1)
MOVED_FOLDER = ({"d/1": "1\n", "d/new": "n\n"}, {"d/new": None}, {"d/1": None, "e/1": "1\n"}, {"e/new": "n\n"}, 1)
MOVED_FILES = ({"a": LINES, "p": LINES.upper()}, {"a": MORE, "p": MORE.upper()},
               {"a": None, "p": None, "b": "top\n" + MORE, "q": "TOP\n" + MORE.upper()}, {"b": TOP, "q": TOP.upper()}, 0)
LINE_ENDS = ({"a": "1\nb\n"}, {"a": "1\nB\n"}, {"a": "1\r\nB\r\n"}, {"a": "1\nb\n"}, 1)


@pytest.mark.parametrize(("local", "history"), [
    ({".gitattributes": UNION}, CONFLICT),
    ({".git/config": "[core]\n\tattributesFile = attrs\n", "attrs": UNION}, CONFLICT),
    ({".git/config": "[merge]\n\tdefault = union\n"}, CONFLICT),
    ({".git/config": "[merge]\n\tdirectoryRenames = true\n"}, MOVED_FOLDER),
    ({".git/config": "[merge]\n\trenames = false\n"}, MOVED_FILES),
    ({".git/config": "[merge]\n\trenameLimit = 1\n"}, MOVED_FILES),
    ({".git/config": "[merge]\n\trenormalize = true\n[core]\n\tautocrlf = true\n"}, LINE_ENDS),
], ids=["worktree-attributes", "attributes-file", "default-driver", "folder-renames", "renames", "limit", "line-ends"])
def test_local_settings_do_not_change_the_answer(own_repo, monkeypatch, local, history):
    monkeypatch.setenv("GITHUB_REPOSITORY", "Owner/repo")
    before, change, later, head, code = history
    own_repo.branch("trunk", before)
    own_repo.commit(change)
    commit = own_repo.sha("trunk")
    own_repo.commit(later)
    _append(own_repo, local)
    assert _check_revert(own_repo, head, _reverts(commit)) == code


def test_replacement_objects_and_grafts_are_not_followed(own_repo, monkeypatch):
    monkeypatch.setenv("GITHUB_REPOSITORY", "Owner/repo")
    message = _reverts(_trunk(own_repo))
    own_repo.branch("clean", UNDO, start="trunk", message=message)
    own_repo.branch("revert-12-feat/x", {"b.txt": BIG}, start="trunk", message=message)
    _git(own_repo.path, "replace", own_repo.sha("revert-12-feat/x"), own_repo.sha("clean"))
    assert own_repo.check("--base", "trunk", *TITLE, *OURS) == 1
    own_repo.branch("side", {"context/GOAL.md": "new\n"})
    own_repo.branch("trunk", {"context/GOAL.md": "new\n", "a.txt": BIG})
    _append(own_repo, {".git/info/grafts": f"{own_repo.sha('trunk')} {own_repo.sha('side')}\n"})
    assert _check_revert(own_repo, {"context/GOAL.md": "goal\n"}, _reverts(own_repo.sha("side"))) == 1


def test_a_submodule_cannot_be_left_out_of_the_diffs(own_repo):
    own_repo.branch("trunk", {"sub.py": 1})
    own_repo.branch("chore/x", {"sub.py": 2}, start="trunk")
    _append(own_repo, {".git/config": "[diff]\n\tignoreSubmodules = all\n"})
    head = ci_anti_slop.Commit(own_repo.path, "chore/x")
    assert [change.path for change in head.changes_since("trunk")] == ["sub.py"]
    assert head.added_lines("trunk", ["sub.py"]) == {"sub.py": {1}}


def test_a_branch_without_changes_passes(repo):
    assert repo.check() == 0


# ------------------------------------------------------------------ acceptance criteria


def test_a_criterion_can_be_named_in_a_test_name_docstring_or_comment(repo):
    test_file = (
        "def test_ac_1_works():\n    assert f()\n\n\n"
        "def test_ac2():\n    assert f()\n\n\n"
        "def test_x():\n    '''Covers AC-3.'''\n    assert f()\n\n\n"
        "def test_y():\n    # AC-4\n    assert f()\n"
    )
    spec = "".join(f"- AC-{n}: x\n" for n in (1, 2, 3, 4))
    repo.branch("feat/x", {"context/specs/x.md": spec, "tests/test_n.py": test_file})
    assert repo.check() == 0


def test_a_longer_number_a_string_or_part_of_a_word_does_not_name_a_criterion(repo, capsys):
    test_file = (
        "def test_ac_10_works():\n    assert f()\n\n\n"
        "# AC-20\ndef test_x():\n    assert 'AC-3'.lower()\n\n\n"
        "def test_mac_4():\n    assert f()\n"
    )
    spec = "".join(f"- AC-{n}: x\n" for n in (1, 2, 3, 4))
    repo.branch("feat/x", {"context/specs/x.md": spec, "tests/test_n.py": test_file})
    assert repo.check() == 1
    assert re.findall(r"AC-(\d+) in", capsys.readouterr().out) == ["1", "2", "3", "4"]


def test_criteria_named_by_earlier_tests_do_not_cover_a_new_spec(repo, capsys):
    shipped = BASE_FILES["tests/test_shipped.py"]
    spec = BASE_FILES["context/specs/shipped.md"]
    repo.branch("feat/new", {
        "context/specs/new.md": spec,
        "tests/test_shipped.py": shipped + "\n\ndef test_more():\n    assert f()\n",
    })
    assert repo.check() == 1
    assert re.findall(r"AC-(\d+) in", capsys.readouterr().out) == ["1", "2", "3"]


def test_a_docstring_line_added_to_an_earlier_test_does_not_cover_a_criterion(repo, capsys):
    old = "def test_ac_1_a():\n    '''Covers AC-2.'''\n"
    new = "def test_ac_1_a():\n    '''Covers AC-2.\n\n    And AC-7.\n    '''\n"
    shipped = BASE_FILES["tests/test_shipped.py"].replace(old, new)
    repo.branch("feat/new", {"context/specs/new.md": "- AC-7: d\n", "tests/test_shipped.py": shipped})
    assert repo.check() == 1
    out = capsys.readouterr().out
    assert "AC-7 in context/specs/new.md is not covered: a criterion counts only" in out
    assert "`def test_ac_7_rejects_empty_input()`" in out


def _uncovered(repo, capsys, cases: dict) -> set:
    """Each case is (source naming AC-0, file name or None). Returns the cases whose criterion is missing."""
    spec, files = "", {}
    for number, (source, name) in enumerate(cases.values(), 1):
        spec += f"- AC-{number}: x\n"
        source = source.replace("AC-0", f"AC-{number}").replace("ac_0", f"ac_{number}")
        files[f"tests/c{number}/{name or 'test_c.py'}"] = source
    repo.branch("feat/x", {"context/specs/x.md": spec, **files})
    repo.check()
    missing = {int(n) for n in re.findall(r"AC-(\d+) in", capsys.readouterr().out)}
    return {case for number, case in enumerate(cases, 1) if number in missing}


BODY = "    assert f()  # AC-0\n"
TEST = "def test_n():\n" + BODY
METHOD = "    def test_n(self):\n        assert f()  # AC-0\n"


def test_only_a_real_test_covers_a_criterion(repo, capsys):
    refused = {
        "loose comment": "# AC-0\n\n\ndef test_n():\n    assert f()\n",
        "comment above a def": "# AC-0\n" + "def test_n():\n    assert f()\n",
        "helper function": "def check():\n" + BODY,
        "nested function": "def build():\n    def test_inner():\n        assert f()  # AC-0\n",
        "other class": "class Helpers:\n" + METHOD,
        "class in other class": "class Helpers:\n    class TestN:\n        def test_n(self):\n            assert f()  # AC-0\n",
        "class with __init__": "class TestN:\n    def __init__(self):\n        pass\n\n" + METHOD,
        "if False": "if False:\n    def test_n():\n        assert f()  # AC-0\n",
        "else of if True": "if True:\n    pass\nelse:\n    def test_n():\n        assert f()  # AC-0\n",
        "no assertion": "def test_ac_0():\n    f()\n",
        "skip": "@pytest.mark.skip(reason='r')\n" + TEST,
        "unittest skip": "from unittest import skip\n@skip('r')\n" + TEST,
        "skip on the class": "@pytest.mark.skip(reason='r')\nclass TestN:\n" + METHOD,
        "class pytestmark": "class TestN:\n    pytestmark = pytest.mark.skip(reason='r')\n" + METHOD,
        "module pytestmark": "pytestmark = [pytest.mark.opensim, pytest.mark.skip(reason='r')]\n" + TEST,
        "skipif True": "@pytest.mark.skipif(True, reason='r')\n" + TEST,
        "skipif without condition": "@pytest.mark.skipif(reason='r')\n" + TEST,
        "unittest skipIf True": "@unittest.skipIf(True, 'r')\n" + TEST,
        "skip call": "def test_n():\n    pytest.skip('r')\n" + BODY,
        "skipTest call": "class TestN:\n    def test_n(self):\n        self.skipTest('r')\n        assert f()  # AC-0\n",
        "fixture": "@pytest.fixture\n" + TEST,
        "aliased fixture": "from pytest import fixture as fx\n@fx()\n" + TEST,
        "module __test__": "__test__ = False\n" + TEST,
        "class __test__": "class TestN:\n    __test__ = False\n" + METHOD,
        "module skip": "pytest.skip('r', allow_module_level=True)\n" + TEST,
        "aliased module skip": "from pytest import skip\nskip('r', allow_module_level=True)\n" + TEST,
        "xfail run=False": "@pytest.mark.xfail(reason='r', run=False)\n" + TEST,
        "skipUnless False": "from unittest import skipUnless\n@skipUnless(False, 'r')\n" + TEST,
    }
    cases = {name: (source, None) for name, source in refused.items()}
    cases |= {"helper file": (TEST, "helpers.py"), "not a test file": (TEST, "tests_c.py")}
    assert set(cases) - _uncovered(repo, capsys, cases) == set()


def test_every_way_of_writing_a_real_test_covers_a_criterion(repo, capsys):
    allowed = {
        "name": "def test_ac_0():\n    assert f()\n",
        "docstring": "def test_n():\n    '''AC-0.'''\n    assert f()\n",
        "inner comment": "def test_n():\n    # AC-0\n    assert f()\n",
        "async": "async def test_n():\n" + BODY,
        "method": "class TestN:\n" + METHOD,
        "nested class": "class TestA:\n    class TestB:\n        def test_n(self):\n            assert f()  # AC-0\n",
        "parametrized": "@pytest.mark.parametrize('x', [1])\ndef test_n(x):\n" + BODY,
        "conditional skipif": "@pytest.mark.skipif(WIN, reason='r')\n" + TEST,
        "string condition": "@pytest.mark.skipif('sys.maxsize < 0', reason='r')\n" + TEST,
        "opensim": "pytestmark = pytest.mark.opensim\n@pytest.mark.opensim\n" + TEST,
        "conditional skip call": "def test_n():\n    if WIN:\n        pytest.skip('r')\n" + BODY,
        "if": "if WIN:\n    def test_n():\n        assert f()  # AC-0\n",
        "else of if False": "if False:\n    pass\nelse:\n    def test_n():\n        assert f()  # AC-0\n",
        "try": "try:\n    import x\nexcept ImportError:\n    pass\nelse:\n    def test_n():\n        assert f()  # AC-0\n",
        "takes a fixture": "def test_n(tmp_path):\n" + BODY,
        "xfail": "@pytest.mark.xfail(reason='r')\n" + TEST,
        "importorskip": "pytest.importorskip('x')\n" + TEST,
        "conditional skipUnless": "@unittest.skipUnless(WIN, 'r')\n" + TEST,
    }
    cases = {name: (source, None) for name, source in allowed.items()}
    cases["suffix file name"] = (TEST, "c_test.py")
    assert _uncovered(repo, capsys, cases) == set()


@pytest.mark.parametrize(
    ("old", "new", "covered"),
    [
        ("    assert f()\n", "    # AC-7\n    assert f()\n", False),
        ("    assert f()\n", "    assert f()\n\n    assert g()\n", False),  # the number was already there
        ("    assert f()\n", "    assert f()\n    assert g()  # AC-7\n", True),
        ("    assert f()\n", "    # AC-7\n    assert f()\n    assert g()\n", True),
        ("def test_old", "@pytest.mark.parametrize('x', [1])\ndef test_old", False),
        ("():\n", "():\n    # AC-7\n", False),
        ("    assert f()\n", "    assert f()  # AC-7\n", False),
        ("    assert f()\n", "    assert g()  # AC-7\n", True),
        ("def test_old_ac_7():\n", "@pytest.mark.usefixtures('y')\ndef test_old_ac_7():\n    # AC-7\n", True),
    ],
)
def test_an_earlier_test_covers_a_criterion_only_with_new_code_and_an_added_number(repo, old, new, covered):
    source = "def test_old_ac_7():\n    '''AC-7 of an earlier spec.'''\n    # AC-7 again\n    assert f()\n"
    repo.branch("base", {"tests/test_earlier.py": source})
    files = {"context/specs/new.md": "- AC-7: d\n", "tests/test_earlier.py": source.replace(old, new)}
    repo.branch("feat/new", files, start="base")
    assert repo.check("--base", "base") == (0 if covered else 1)


OLD = "@pytest.mark.parametrize('x', [1])\ndef test_old(x):\n    assert f(x)\n"


@pytest.mark.parametrize(
    ("path", "new", "covered"),
    [
        ("test_a.py", OLD.replace("[1])", "[1, 2])  # AC-7"), False),  # outside the test
        ("test_a.py", OLD.replace("[1]", "[1, 2]").replace("f(x)", "f(x)  # AC-7"), True),  # a new parametrize value
        ("test_a.py", OLD.replace("f(x)", "f(\n        x,\n    )  # AC-7"), False),  # reformatted
        ("test_a.py", OLD.replace("test_old", "test_ac_7_renamed"), False),  # renamed
        ("test_b.py", OLD.replace("f(x)", "f(x)  # AC-7"), False),  # moved
        ("test_b.py", OLD + "    assert x  # AC-7\n", True),  # moved, with a new assertion
        ("test_a.py", OLD + "\n\ndef test_new(): '''AC-7.'''; assert g()\n", True),  # new, on one line
    ],
)
def test_a_test_gained_code_only_if_no_earlier_test_has_the_same_tree(repo, path, new, covered):
    repo.branch("base", {"tests/test_a.py": OLD})
    files = {"tests/test_a.py": None, f"tests/{path}": new}
    repo.branch("feat/new", {"context/specs/new.md": "- AC-7: d\n", **files}, start="base")
    assert repo.check("--base", "base") == (0 if covered else 1)


def test_tests_that_cover_no_criterion_still_need_an_assertion(repo, capsys):
    cases = [
        "class Helpers:\n    def test_n(self):\n        f()\n",
        "if False:\n    def test_n():\n        f()\n",
        "@pytest.mark.skip(reason='r')\ndef test_n():\n    f()\n",
    ]
    assert repo.flagged(capsys, "tests", cases) == {0: [2], 1: [2], 2: [2]}


def test_feature_spec_without_criteria_fails(repo, capsys):
    repo.branch("feat/x", {"context/specs/x.md": "# X\n"})
    assert repo.check() == 1
    assert "no AC-#" in capsys.readouterr().out


# ------------------------------------------------------------------ repository-wide checks


def test_context_file_line_caps(repo, capsys):
    caps = {"context/GOAL.md": 80, "context/STATE.md": 100, "context/ARCHITECTURE.md": 120}
    repo.branch("chore/size", {"context/specs/size.md": "# S\n", **{p: "l\n" * n for p, n in caps.items()}})
    assert repo.check() == 0
    repo.commit({p: "l\n" * (n + 1) for p, n in caps.items()})
    assert repo.check() == 1
    out = capsys.readouterr().out
    assert all(f"{path} has {limit + 1} lines" in out for path, limit in caps.items())


def test_missing_context_file_is_an_error(repo, capsys):
    repo.branch("fix/gone", {"context/STATE.md": None})
    assert repo.check() == 1
    assert "context/STATE.md is missing" in capsys.readouterr().out


def test_reference_file_and_total_size_caps(repo, capsys):
    files = {f"context/references/{i}.bin": b"\0" * 500 * 1024 for i in range(10)}
    repo.branch("chore/refs", {**files, "context/specs/refs.md": "# S\n"})
    assert repo.check() == 0
    repo.commit({"context/references/big.bin": b"\0" * (500 * 1024 + 1)})
    assert repo.check() == 1
    out = capsys.readouterr().out
    assert "context/references/big.bin is" in out
    assert "context/references/ holds" in out


# ------------------------------------------------------------------ added lines


def test_justified_suppressions_and_strings_pass(repo, capsys):
    cases = [
        "import os  # noqa: F401",
        "x = f()  # type: ignore[attr-defined] -- C binding",
        "x = f()  # pyright: ignore[reportAny] -- C binding",
        "x = '# noqa and # type: ignore in a string'",
        "# pyright: strict",
    ]
    assert repo.flagged(capsys, "src", [line + "\n" for line in cases]) == {}


def test_unjustified_suppressions_fail_with_their_line(repo, capsys):
    cases = [
        "import os  # noqa",
        "import os  #NOQA",
        "# ruff: noqa",
        "x = f()  # type: ignore",
        "x = f()  # type: ignore[attr-defined]",
        "x = f()  # type: ignore[attr-defined] --",
        "x = f()  # type: ignore -- reason but no code",
        "x = f()  # pyright: ignore",
        "x = f()  # type: ignore[attr-defined] -- C binding  # type: ignore",
        "x = f()  # type: ignore[attr-defined] -- C binding  # pyright: ignore",
        "x = f()  # pyright: ignore[reportAny] -- C binding  #type:ignore[misc]",
        "# pyright: basic",
        "# pyright: standard",
        "#pyright:off",
        "# pyright: reportMissingImports=false",
        "# pyright: strict, reportMissingImports=false",
    ]
    flagged = repo.flagged(capsys, "src", ["x = 1\n" + line + "\n" for line in cases])
    assert flagged == {i: [2] for i in range(len(cases))}


def test_at_most_two_type_ignores_per_diff(repo, capsys):
    line = "x = f()  # type: ignore[a] -- C binding\n"
    repo.branch("fix/s", {"src/a.py": line * 2})
    assert repo.check() == 0
    repo.commit({"src/b.py": line})
    assert repo.check() == 1
    assert "3 added type ignores" in capsys.readouterr().out


def test_only_added_lines_are_checked(repo):
    # tests/test_old.py already has a bare suppression and a test without an assertion.
    repo.branch("fix/s", {"tests/test_old.py": "import pytest\n\n\ndef test_old():\n    pass  # noqa\n\n\nX = 1\n"})
    assert repo.check() == 0


def test_skips_without_a_reason_fail(repo, capsys):
    cases = [
        "@pytest.mark.skip\ndef test_n():\n    assert f()\n",
        "@pytest.mark.skip()\ndef test_n():\n    assert f()\n",
        "@pytest.mark.skipif(True, reason=' ')\ndef test_n():\n    assert f()\n",
        "@pytest.mark.xfail(strict=True)\ndef test_n():\n    assert f()\n",
        "pytestmark = pytest.mark.xfail\n",
        "def test_n():\n    assert f()\n    pytest.skip()\n",
        "def test_n():\n    assert f()\n    pytest.xfail('')\n",
        "@unittest.skip('')\ndef test_n():\n    assert f()\n",
        "@unittest.skip\ndef test_n():\n    assert f()\n",
        "from pytest import skip\ndef test_n():\n    assert f()\n    skip()\n",
        "from pytest import xfail as later\ndef test_n():\n    assert f()\n    later()\n",
        "from pytest import mark\n@mark.skip\ndef test_n():\n    assert f()\n",
        "from pytest import mark as m\n@m.xfail()\ndef test_n():\n    assert f()\n",
        "import pytest as pt\ndef test_n():\n    assert f()\n    pt.skip()\n",
        "from unittest import skip\n@skip\ndef test_n():\n    assert f()\n",
    ]
    assert set(repo.flagged(capsys, "tests", cases)) == set(range(len(cases)))


def test_skips_with_a_reason_pass(repo, capsys):
    cases = [
        "@pytest.mark.skip(reason='needs a GPU')\ndef test_n():\n    assert f()\n",
        "@pytest.mark.skip('needs a GPU')\ndef test_n():\n    assert f()\n",
        "@pytest.mark.skipif(WIN, reason=WHY)\ndef test_n():\n    assert f()\n",
        "def test_n():\n    assert f()\n    pytest.skip(f'no {x}')\n",
        "from pytest import skip\ndef test_n():\n    assert f()\n    skip('needs a GPU')\n",
        "from queue import skip\ndef test_n():\n    assert f()\n    skip()\n",
    ]
    assert repo.flagged(capsys, "tests", cases) == {}


def test_recognised_assertions_pass(repo, capsys):
    cases = [
        "assert f() == 1",
        "assert False, 'unreachable'",
        "with pytest.raises(ValueError):\n        f()",
        "with pytest.warns(UserWarning):\n        f()",
        "pytest.fail('no')",
        "self.assertEqual(1, f())",
        "np.testing.assert_allclose(f(), 1)",
        "assert_bundle(f())",
        "_assert_same(f())",
    ]
    sources = [f"def test_n(self):\n    {body}\n" for body in cases]
    assert repo.flagged(capsys, "tests", sources) == {}


def test_new_test_without_an_assertion_fails(repo, capsys):
    cases = [
        "def test_n():\n    f()\n",
        "async def test_n():\n    print(f())\n",
        "class TestN:\n    def test_n(self):\n        f()\n",
    ]
    assert repo.flagged(capsys, "tests", cases) == {0: [1], 1: [1], 2: [2]}


def test_replacing_the_assertion_of_an_existing_test_fails(repo, capsys):
    shipped = BASE_FILES["tests/test_shipped.py"]
    spec = {"context/specs/neuter.md": "# Neuter\n"}
    repo.branch("chore/neuter", {**spec, "tests/test_shipped.py": shipped.replace("assert f()", "f()")})
    assert repo.check() == 1
    assert "tests/test_shipped.py:1: test_ac_1_a has no assertion" in capsys.readouterr().out
    repo.branch("chore/neuter", {**spec, "tests/test_shipped.py": shipped.replace("assert f()", "assert g()")})
    assert repo.check() == 0


@pytest.mark.parametrize(("old", "new", "lost"), [
    ("    assert y\n    assert y > 1\n", "", ["5: test_two"]),
    ("    assert y\n    assert y > 1\n", "    # assert y\n    # assert y > 1\n", ["5: test_two"]),
    ("        assert y == 3\n", "", ["25: test_m"]),
    ("    assert x\n", "    print(x)\n", ["11: test_helped"]),
], ids=["deleted", "commented-out", "method", "helper"])
def test_an_existing_test_that_loses_its_last_assertion_fails(repo, capsys, old, new, lost):
    kept = BASE_FILES["tests/test_kept.py"]
    assert kept.count(old) == 1
    repo.branch("fix/lose", {"tests/test_kept.py": kept.replace(old, new)})
    assert repo.check() == 1
    assert re.findall(r"test_kept\.py:(\d+: \w+) has no assertion", capsys.readouterr().out) == lost


@pytest.mark.parametrize("gone", [
    "    assert y > 1\n",
    "def test_two():\n    y = f()\n    assert y\n    assert y > 1\n\n\n",
    "\n\nclass TestB:\n    def test_m(self):\n        y = f()\n        assert y == 3\n",
], ids=["one-of-two", "whole-test", "whole-class"])
def test_removing_a_spare_assertion_or_a_whole_test_is_allowed(repo, gone):
    kept = BASE_FILES["tests/test_kept.py"]
    assert kept.count(gone) == 1
    repo.branch("fix/trim", {"tests/test_kept.py": kept.replace(gone, "")})
    assert repo.check() == 0


def test_a_base_file_that_does_not_parse_is_not_compared(repo):
    repo.branch("base", {"tests/test_broken.py": "def test_n(:\n"})
    repo.branch("fix/repair", {"tests/test_broken.py": "def test_n():\n    assert f()\n"}, start="base")
    assert repo.check("--base", "base") == 0


def test_an_untouched_test_without_an_assertion_is_left_alone(repo):
    old = BASE_FILES["tests/test_old.py"]
    repo.branch("chore/append", {
        "context/specs/append.md": "# Append\n",
        "tests/test_old.py": old + "\n\ndef test_new():\n    assert f()\n",
    })
    assert repo.check() == 0


def test_calling_a_test_helper_that_asserts_is_an_assertion(repo, capsys):
    cases = [
        "def expect(x):\n    assert x\n\n\ndef test_n():\n    expect(f())\n",
        "def a(x):\n    b(x)\n\n\ndef b(x):\n    a(x)\n    assert x\n\n\ndef test_n():\n    a(f())\n",
        "from fixtures.helpers import check as ok\n\n\ndef test_n():\n    ok(f())\n",
        "from fixtures import helpers\n\n\ndef test_n():\n    helpers.check(f())\n",
        "import fixtures.helpers\n\n\ndef test_n():\n    fixtures.helpers.check(f())\n",
        "from .fixtures.helpers import check\n\n\ndef test_n():\n    check(f())\n",
        "from tests.fixtures.helpers import check\n\n\ndef test_n():\n    check(f())\n",
        "class TestN:\n    def ok(self, x):\n        assert x\n\n    def test_n(self):\n        self.ok(f())\n",
        "from pytest import raises\n\n\ndef test_n():\n    with raises(ValueError):\n        f()\n",
    ]
    assert repo.flagged(capsys, "tests", cases) == {}


def test_calling_a_helper_that_does_not_assert_is_not_an_assertion(repo, capsys):
    cases = [
        "def show(x):\n    print(x)\n\n\ndef test_n():\n    show(f())\n",
        "def loop(x):\n    loop(x)\n\n\ndef test_n():\n    loop(f())\n",
        "def weak(x):\n    assert True\n\n\ndef test_n():\n    weak(f())\n",
        "from fixtures.helpers import quiet\n\n\ndef test_n():\n    quiet(f())\n",
        "from elsewhere import check\n\n\ndef test_n():\n    check(f())\n",
        "from fixtures.helpers import check\n\n\ndef test_n():\n    f(check)\n",
    ]
    assert repo.flagged(capsys, "tests", cases) == {0: [5], 1: [5], 2: [2, 5], 3: [4], 4: [4], 5: [4]}


def test_assertions_that_cannot_fail_are_errors(repo, capsys):
    cases = [
        "True", "1", "'text'", "not False", "(f(), 'message')", "1 == 1", "f() or True",
    ]
    sources = [f"def test_n():\n    assert f()\n    assert {expression}\n" for expression in cases]
    assert repo.flagged(capsys, "tests", sources) == {i: [3] for i in range(len(cases))}


def test_an_unparsable_python_file_is_an_error(repo, capsys):
    repo.branch("fix/s", {"src/a.py": "def (:\n"})
    assert repo.check() == 1
    assert "src/a.py does not parse" in capsys.readouterr().out


def test_a_python_file_marked_binary_is_still_scanned(own_repo, capsys):
    own_repo.branch("chore/b", {
        ".gitattributes": "*.py -diff\n", "src/a.py": "import os  # noqa\n", "context/specs/b.md": "# B\n",
    })
    own_repo.checkout()  # git reads .gitattributes from the working tree
    assert own_repo.check() == 1
    assert "src/a.py:1: " in capsys.readouterr().out


# ------------------------------------------------------------------ reporting


def test_every_problem_is_reported_at_once_as_annotations(repo, capsys, monkeypatch):
    monkeypatch.setenv("GITHUB_ACTIONS", "true")
    repo.branch("docs/x", {"src/a.py": "import os  # noqa\n", "context/STATE.md": None})
    assert repo.check() == 1
    errors = [line for line in capsys.readouterr().out.splitlines() if line.startswith("::error::")]
    assert len(errors) == 3


@pytest.mark.parametrize("option", ["--base", "--head"])
def test_an_unresolvable_ref_is_exit_2(repo, capsys, option):
    repo.branch("fix/s", {"src/a.py": "x = 2\n"})
    assert repo.check(option, "no-such-ref") == 2
    assert "no-such-ref" in capsys.readouterr().out


def test_unrelated_histories_are_exit_2(repo):
    repo.branch("fix/s", {"src/a.py": "x = 2\n"}, start=None)
    assert repo.check() == 2


def test_the_command_line_checks_the_checked_out_branch_by_default(own_repo):
    own_repo.branch("docs/x", {"a.txt": "1\n"})
    own_repo.checkout()
    done = subprocess.run(
        [sys.executable, str(SCRIPTS / "ci_anti_slop.py"), "--base", "main"],
        cwd=own_repo.path, capture_output=True, text=True, check=False,
    )
    assert (done.returncode, done.stderr) == (1, "")
    assert "context/specs/x.md" in done.stdout


# ------------------------------------------------------------------ git subprocess budget


def _record_git_calls(monkeypatch) -> list[tuple[str, bytes]]:
    calls: list[tuple[str, bytes]] = []
    real_git = ci_anti_slop.Commit.git

    def tracked(self, *args: str, what: str = "", stdin: bytes = b"") -> bytes:
        calls.append((args[0], stdin))
        return real_git(self, *args, what=what, stdin=stdin)

    monkeypatch.setattr(ci_anti_slop.Commit, "git", tracked)
    return calls


def test_commit_read_caches_blobs_and_skips_empty_cat_file(repo, monkeypatch):
    repo.branch("chore/dups", {"src/dup1.py": "same = 1\n", "src/dup2.py": "same = 1\n", "src/other.py": "other = 2\n"})
    commit = ci_anti_slop.Commit(repo.path, "chore/dups")
    calls = _record_git_calls(monkeypatch)

    assert commit.read([]) == {}
    assert commit.read(["does/not/exist.py"]) == {}
    assert calls == []

    # Two paths sharing one blob object ID trigger a single cat-file entry, not two.
    assert commit.read(["src/dup1.py", "src/dup2.py"]) == {"src/dup1.py": b"same = 1\n", "src/dup2.py": b"same = 1\n"}
    assert [sub for sub, _ in calls] == ["cat-file"]
    assert len(calls[0][1].splitlines()) == 1

    # Re-reading either path hits the cache with no git call.
    assert commit.read(["src/dup2.py"]) == {"src/dup2.py": b"same = 1\n"}
    assert len(calls) == 1

    # Mixed cached + uncached read fetches only the uncached blob OID.
    assert commit.read(["src/dup1.py", "src/other.py"]) == {"src/dup1.py": b"same = 1\n", "src/other.py": b"other = 2\n"}
    assert [sub for sub, _ in calls] == ["cat-file", "cat-file"]
    assert len(calls[1][1].splitlines()) == 1


def test_main_skips_base_commit_and_batches_reads_when_no_tests_changed(repo, monkeypatch):
    repo.branch("fix/typo", {"src/a.py": "x = 2\n"})
    calls = _record_git_calls(monkeypatch)

    assert repo.check() == 0
    subs = [sub for sub, _ in calls]
    assert subs.count("rev-parse") == 1
    assert subs.count("ls-tree") == 1
    assert subs.count("cat-file") == 1
    assert not {"log", "rev-list", "merge-tree"} & set(subs)  # only a revert pays for these


def test_main_reuses_fork_point_sha_and_skips_empty_base_cat_file_for_new_test(repo, monkeypatch):
    repo.branch("feat/new-test", {"context/specs/new-test.md": SPEC, "tests/test_brand_new.py": GOOD_TEST})
    calls = _record_git_calls(monkeypatch)

    assert repo.check() == 0
    subs = [sub for sub, _ in calls]
    assert subs.count("rev-parse") == 1
    assert subs.count("ls-tree") == 2
    assert subs.count("cat-file") == 1
