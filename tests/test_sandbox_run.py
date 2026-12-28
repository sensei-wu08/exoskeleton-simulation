"""scripts/sandbox_run.py: guards, limits, process cleanup and the metrics.json contract.

Most tests run a stand-in ``griplab.cli`` inside a throwaway worktree, so each failure mode can be
produced on purpose in about a second. One test runs the real command line.
"""
import json
import os
import shutil
import signal
import subprocess
import sys
import threading
import time
from dataclasses import replace
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "scripts"))

import sandbox_env  # noqa: E402
import sandbox_run  # noqa: E402

# The case file says what the stand-in does.
FAKE_CLI = '''
import argparse, json, os, subprocess, sys, time, uuid
from pathlib import Path

parser = argparse.ArgumentParser()
for name in ("command", "case", "--out", "--backend"):
    parser.add_argument(name)
args = parser.parse_args()
out, backend = Path(args.out), args.backend
spec = json.loads(Path(args.case).read_text(encoding="utf-8"))
if "fill_mb" in spec:
    Path(os.environ["TMP"], "big.bin").write_bytes(b"x" * int(spec["fill_mb"] * 2**20))
if spec.get("grandchild"):
    child = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"])
    Path(os.environ["TMP"], "grandchild.pid").write_text(str(child.pid))
for i in range(spec.get("print_lines", 0)):
    print(f"line {i}")
time.sleep(spec.get("sleep", 0))
bundle = out / uuid.uuid4().hex
bundle.mkdir(parents=True)
seen = {k: os.environ.get(k) for k in ("PYTHONPATH", "TMP", "TEMP", "MPLBACKEND")}
(bundle / "seen.json").write_text(json.dumps({**seen, "backend": backend}))
text = spec.get("report_text")
if text is None:
    checks = [None if v is None else {"outcome": "pass", "value": v} for v in spec.get("diffs", [None])]
    first = next((c for c in checks if c), None)
    text = json.dumps({"poses": [{"reference_check": c} for c in checks],
                       "reference_comparison": first and {"check": first}})
(bundle / "report.json").write_text(text)
sys.exit(spec.get("exit", 0))
'''

LIMITS = sandbox_run.Limits(deadline_sec=30, min_free_mb=0, size_check_sec=0.1)


def make_worktree(root: Path) -> Path:
    (root / "src" / "griplab").mkdir(parents=True)
    (root / "src" / "griplab" / "__init__.py").write_text("")
    (root / "src" / "griplab" / "cli.py").write_text(FAKE_CLI)
    for name in (*sandbox_run.OPENSIM_CASES, sandbox_run.ANALYTIC_CASE):
        (root / name).parent.mkdir(parents=True, exist_ok=True)
        (root / name).write_text("{}")
    return root


@pytest.fixture
def worktree(tmp_path):
    return make_worktree(tmp_path / "tree")


def clean_env(state: Path) -> dict[str, str]:
    """The real environment without CI or any machine-local griplab setting."""
    dropped = {"CI", "GRIPLAB_MODEL", "GRIPLAB_PYTHON"}
    kept = {k: v for k, v in os.environ.items() if k not in dropped}
    return {**kept, "ORCA_AI_OS_STATE_DIR": str(state)}


@pytest.fixture
def env(tmp_path):
    return clean_env(tmp_path / "state")


@pytest.fixture
def limits(tmp_path):
    return replace(LIMITS, mutex_name=f"orca-test-{os.getpid()}-{tmp_path.name}")


def add_case(root: Path, name: str, **spec) -> str:
    (root / "cases").mkdir(exist_ok=True)
    (root / "cases" / f"{name}.json").write_text(json.dumps(spec))
    return f"cases/{name}.json"


def metrics_of(root: Path) -> dict:
    def refuse(name):
        raise AssertionError(f"metrics.json holds {name}")

    text = (root / ".sandbox/artifacts/metrics.json").read_text(encoding="utf-8")
    assert json.dumps(str(root))[1:-1] not in text
    assert root.as_posix() not in text
    return json.loads(text, parse_constant=refuse)


def run(root, env, limits, *cases, backend="analytic", reset=False):
    """Run the sandbox and return its metrics; their exit code must be the returned one."""
    options = sandbox_run.Options(cases=cases, backend=backend, reset=reset)
    code = sandbox_run.run(root, options, env, limits)
    metrics = metrics_of(root)
    assert metrics["exit_code"] == code
    return metrics


def alive(pid: int) -> bool:
    if sys.platform == "win32":
        out = subprocess.run(["tasklist", "/FI", f"PID eq {pid}", "/NH"], capture_output=True, text=True, check=True)
        return str(pid) in out.stdout.split()
    try:
        # A killed orphan can stay a zombie until init reaps it; a zombie is dead.
        return Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[0] != "Z"
    except FileNotFoundError:
        return False


def assert_dies(pid: int) -> None:
    give_up = time.monotonic() + 5
    while alive(pid) and time.monotonic() < give_up:
        time.sleep(0.1)
    assert not alive(pid)


# ------------------------------------------------------------------ passing runs


@pytest.fixture(scope="module")
def default_run(tmp_path_factory):
    """One analytic run with every default, shared by the tests that only read its result."""
    tmp_path = tmp_path_factory.mktemp("default_run")
    root = make_worktree(tmp_path / "tree")
    limits = replace(LIMITS, mutex_name=f"orca-test-{os.getpid()}-{tmp_path.name}")
    return root, run(root, clean_env(tmp_path / "state"), limits)


@pytest.mark.xdist_group("sandbox_default_run")
def test_analytic_run_passes_and_the_unchecked_reference_is_unknown_not_zero(default_run):
    _, metrics = default_run
    assert (metrics["schema_version"], metrics["status"], metrics["exit_code"]) == (1, "passed", 0)
    assert metrics["backend"] == "analytic"
    assert metrics["targets"]["cases_passed"] == {
        "value": 1, "unit": "cases", "op": "==", "threshold": 1, "passed": True,
    }
    reference = metrics["targets"]["reference_regression_max_nm"]
    assert (reference["value"], reference["passed"]) == (None, None)
    assert reference["reason"]
    assert metrics["duration_sec"] > 0


@pytest.mark.xdist_group("sandbox_default_run")
def test_child_runs_this_worktrees_code_with_temporaries_in_the_sandbox(default_run):
    worktree, metrics = default_run
    seen_path = next(p for p in metrics["artifacts"] if p.endswith("seen.json"))
    seen = json.loads((worktree / seen_path).read_text())
    assert Path(seen["PYTHONPATH"]) == worktree / "src"
    assert Path(seen["TMP"]) == Path(seen["TEMP"]) == worktree / ".sandbox" / "tmp"
    assert (seen["MPLBACKEND"], seen["backend"]) == ("Agg", "analytic")


@pytest.mark.xdist_group("sandbox_default_run")
def test_artifacts_are_repo_relative_posix_paths_that_exist(default_run):
    worktree, metrics = default_run
    artifacts = metrics["artifacts"]
    assert ".sandbox/artifacts/metrics.json" in artifacts
    assert any(p.startswith(".sandbox/artifacts/runs/analytic_case/") for p in artifacts)
    assert all((worktree / p).is_file() for p in artifacts)


def test_the_largest_reference_difference_over_all_poses_and_cases_is_reported(worktree, env, limits):
    # report.json's own reference_comparison shows only the first passing pose (1e-12 here).
    one = add_case(worktree, "one", diffs=[1e-12, 5e-11, None])
    two = add_case(worktree, "two", diffs=[0.0])
    reference = run(worktree, env, limits, one, two)["targets"]["reference_regression_max_nm"]
    assert (reference["value"], reference["unit"], reference["op"]) == (5e-11, "N·m", "<=")
    assert (reference["threshold"], reference["passed"]) == (1e-10, True)


def test_git_sha_is_null_with_a_reason_outside_a_repository(worktree, env, limits):
    metrics = run(worktree, {**env, "GIT_CEILING_DIRECTORIES": str(worktree.parent)}, limits)
    assert metrics["git_sha"] is None
    assert metrics["git_sha_reason"]


def test_real_griplab_command_line_gives_a_readable_bundle(worktree, env, limits):
    shutil.rmtree(worktree / "src")
    shutil.copytree(REPO / "src" / "griplab", worktree / "src" / "griplab")
    shutil.copy(REPO / sandbox_run.ANALYTIC_CASE, worktree / sandbox_run.ANALYTIC_CASE)
    metrics = run(worktree, env, limits)
    assert metrics["status"] == "passed"
    report = next(p for p in metrics["artifacts"] if p.endswith("report.json"))
    assert json.loads((worktree / report).read_text(encoding="utf-8"))["source"] == "synthetic_fixture"


# ------------------------------------------------------------------ failing runs


@pytest.mark.parametrize("code", [1, 5, 6, 7])
def test_any_nonzero_case_exit_fails_the_run(worktree, env, limits, code):
    bad, good = add_case(worktree, "bad", exit=code), add_case(worktree, "good")
    metrics = run(worktree, env, limits, bad, good)
    assert (metrics["status"], metrics["exit_code"]) == ("failed", 1)
    assert metrics["targets"]["cases_passed"]["value"] == 1
    assert metrics["targets"]["cases_passed"]["passed"] is False
    assert [(c["case"], c["exit_code"]) for c in metrics["cases"]] == [(bad, code), (good, 0)]


def test_a_reference_difference_over_the_target_fails_the_run(worktree, env, limits):
    case = add_case(worktree, "drift", diffs=[2e-10])
    metrics = run(worktree, env, limits, case)
    assert metrics["status"] == "failed"
    assert metrics["targets"]["reference_regression_max_nm"]["passed"] is False


@pytest.mark.parametrize("text", ["not json", "[]", '{"poses": [{"reference_check": {"value": NaN}}]}'])
def test_an_unreadable_report_fails_its_case(worktree, env, limits, text):
    case = add_case(worktree, "odd", report_text=text)
    metrics = run(worktree, env, limits, case)
    assert metrics["status"] == "failed"
    assert metrics["targets"]["cases_passed"]["value"] == 0


def test_traceback_keeps_the_tail_within_its_caps_and_a_later_success_removes_it(worktree, env, limits):
    traceback = worktree / ".sandbox/artifacts/traceback.txt"
    metrics = run(worktree, env, limits, add_case(worktree, "noisy", print_lines=30_000, exit=1))
    text = traceback.read_text(encoding="utf-8")
    assert "line 29999" in text
    assert len(text.splitlines()) <= 500
    assert traceback.stat().st_size <= 100 * 1024
    assert ".sandbox/artifacts/traceback.txt" in metrics["artifacts"]
    run(worktree, env, limits)
    assert not traceback.exists()


def test_traceback_byte_cap_applies_to_long_lines():
    assert len(sandbox_run.tail_text("é" * 300_000).encode()) <= 100 * 1024


@pytest.mark.parametrize("case", ["../outside.json", "cases/missing.json"])
def test_a_case_outside_the_repo_or_missing_fails_with_metrics(worktree, env, limits, case):
    (worktree.parent / "outside.json").write_text("{}")
    metrics = run(worktree, env, limits, case)
    assert (metrics["status"], metrics["exit_code"]) == ("failed", 1)
    assert metrics["targets"]["cases_passed"]["passed"] is None


def test_two_cases_with_one_name_are_refused(worktree, env, limits):
    (worktree / "other").mkdir()
    (worktree / "other" / "same.json").write_text("{}")
    metrics = run(worktree, env, limits, add_case(worktree, "same"), "other/same.json")
    assert (metrics["status"], metrics["cases"]) == ("failed", [])


def test_an_unexpected_exception_still_writes_metrics(worktree, env, limits, monkeypatch):
    def explode(*_args):
        raise RuntimeError("boom")

    monkeypatch.setattr(sandbox_run, "run_cases", explode)
    metrics = run(worktree, env, limits)
    assert (metrics["status"], metrics["exit_code"]) == ("failed", 1)
    assert "RuntimeError: boom" in (worktree / ".sandbox/artifacts/traceback.txt").read_text()


# ------------------------------------------------------------------ backend choice


@pytest.fixture
def model(tmp_path):
    path = tmp_path / "wrist.osim"
    path.write_text("")
    return path


def fake_opensim(root: Path, *, importable: bool = True) -> None:
    """An opensim module in src/, which leads PYTHONPATH, so the real one is never loaded."""
    (root / "src" / "opensim.py").write_text("" if importable else "raise ImportError('no')")


def test_auto_uses_opensim_when_the_model_and_the_package_are_there(worktree, env, limits, model):
    fake_opensim(worktree)
    for name in sandbox_run.OPENSIM_CASES:
        (worktree / name).write_text('{"diffs": [0.0]}')
    metrics = run(worktree, {**env, "GRIPLAB_MODEL": str(model)}, limits, backend="auto")
    assert (metrics["status"], metrics["backend"]) == ("passed", "opensim")
    assert tuple(c["case"] for c in metrics["cases"]) == sandbox_run.OPENSIM_CASES
    assert metrics["targets"]["reference_regression_max_nm"]["value"] == 0.0


def test_default_opensim_cases_that_compare_no_reference_fail(worktree, env, limits, model):
    metrics = run(worktree, {**env, "GRIPLAB_MODEL": str(model)}, limits, backend="opensim")
    assert metrics["status"] == "failed"
    assert metrics["targets"]["cases_passed"]["passed"] is True
    assert metrics["targets"]["reference_regression_max_nm"]["value"] is None


def test_auto_without_opensim_runs_analytic_and_says_why(worktree, env, limits, model):
    fake_opensim(worktree, importable=False)
    metrics = run(worktree, {**env, "GRIPLAB_MODEL": str(model)}, limits, backend="auto")
    assert (metrics["status"], metrics["backend"]) == ("passed", "analytic")
    assert "opensim" in metrics["backend_reason"]


def test_explicit_opensim_without_a_model_fails_and_never_falls_back(worktree, env, limits):
    metrics = run(worktree, env, limits, backend="opensim")
    assert (metrics["status"], metrics["cases"]) == ("failed", [])


def test_a_wrong_model_path_fails_without_printing_it_in_metrics(worktree, env, limits):
    gone = str(worktree / "gone.osim")
    metrics = run(worktree, {**env, "GRIPLAB_MODEL": gone}, limits, backend="auto")
    assert metrics["status"] == "failed"
    assert "GRIPLAB_MODEL" in (worktree / ".sandbox/artifacts/traceback.txt").read_text()


# ------------------------------------------------------------------ guards


def run_while_mutex_is_held(root, env, limits, **kw):
    """The Windows mutex belongs to a thread, so the run goes in another one."""
    results = []
    with sandbox_env.os_mutex(limits.mutex_name, 5):
        worker = threading.Thread(target=lambda: results.append(run(root, env, limits, **kw)))
        worker.start()
        worker.join()
    return results[0]


def test_a_second_sandbox_defers_and_resets_nothing(worktree, env, limits):
    kept = worktree / ".sandbox" / "data" / "keep.txt"
    kept.parent.mkdir(parents=True)
    kept.write_text("in use")
    metrics = run_while_mutex_is_held(worktree, env, limits, reset=True)
    assert (metrics["status"], metrics["exit_code"]) == ("deferred", 75)
    assert metrics["targets"]["cases_passed"]["value"] is None
    assert kept.exists()


def test_low_memory_defers(worktree, env, limits):
    metrics = run(worktree, env, replace(limits, min_free_mb=10**9))
    assert (metrics["status"], metrics["exit_code"]) == ("deferred", 75)
    assert "RAM" in metrics["reason"]


def test_ci_skips_the_mutex_and_memory_guards(worktree, env, limits):
    strict = replace(limits, min_free_mb=10**9)
    assert run_while_mutex_is_held(worktree, {**env, "CI": "true"}, strict)["status"] == "passed"


# ------------------------------------------------------------------ limits


def test_timeout_kills_the_whole_process_tree(worktree, env, limits):
    case = add_case(worktree, "hang", grandchild=True, sleep=60)
    metrics = run(worktree, env, replace(limits, deadline_sec=3), case)
    assert (metrics["status"], metrics["exit_code"]) == ("timeout", 124)
    assert metrics["duration_sec"] < 15
    assert_dies(int((worktree / ".sandbox/tmp/grandchild.pid").read_text()))


def test_a_process_left_behind_by_a_finished_case_is_killed(worktree, env, limits):
    case = add_case(worktree, "leaky", grandchild=True)
    assert run(worktree, env, limits, case)["status"] == "passed"
    assert_dies(int((worktree / ".sandbox/tmp/grandchild.pid").read_text()))


@pytest.mark.parametrize("sleep", [60, 0], ids=["while running", "after a quick finish"])
def test_a_sandbox_over_its_size_limit_is_stopped(worktree, env, limits, sleep):
    small = replace(limits, max_bytes=2**20)
    metrics = run(worktree, env, small, add_case(worktree, "big", fill_mb=2, sleep=sleep))
    assert (metrics["status"], metrics["exit_code"]) == ("size_limit", 125)
    assert metrics["duration_sec"] < 20


# ------------------------------------------------------------------ reset


def test_reset_clears_the_three_folders_and_nothing_else(worktree, env, limits):
    sandbox = worktree / ".sandbox"
    for name in ("tmp", "data", "artifacts", "other"):
        (sandbox / name).mkdir(parents=True)
        (sandbox / name / "old.txt").write_text("old")
    run(worktree, env, limits, reset=True)
    assert [n for n in ("tmp", "data", "artifacts", "other") if (sandbox / n / "old.txt").exists()] == ["other"]


def link_folder(link: Path, target: Path) -> None:
    """A junction on Windows (needs no privilege), a symlink elsewhere."""
    if sys.platform == "win32":
        import _winapi

        _winapi.CreateJunction(str(target), str(link))
    else:
        link.symlink_to(target, target_is_directory=True)


def test_reset_refuses_a_linked_folder_and_keeps_its_target(worktree, env, limits, tmp_path):
    outside = tmp_path / "precious"
    outside.mkdir()
    (outside / "data.txt").write_text("keep")
    (worktree / ".sandbox").mkdir()
    link_folder(worktree / ".sandbox" / "data", outside)
    metrics = run(worktree, env, limits, reset=True)
    assert metrics["status"] == "failed"
    assert (outside / "data.txt").read_text() == "keep"


@pytest.mark.parametrize("link", [".sandbox", ".sandbox/artifacts"])
def test_nothing_is_written_through_a_linked_sandbox(worktree, env, limits, tmp_path, link, capsys):
    outside = tmp_path / "precious"
    outside.mkdir()
    (worktree / link).parent.mkdir(exist_ok=True)
    link_folder(worktree / link, outside)
    assert sandbox_run.run(worktree, sandbox_run.Options(), env, limits) == 1
    assert list(outside.iterdir()) == []
    assert "metrics.json was not written" in capsys.readouterr().err


# ------------------------------------------------------------------ command line


def test_command_line_options_reach_the_run(monkeypatch):
    seen = []
    monkeypatch.setattr(sandbox_run, "run", lambda root, options, *_: seen.append((root, options)) or 75)
    argv = ["--reset", "--backend", "analytic", "--case", "a.json", "--case", "b.json"]
    assert sandbox_run.main(argv) == 75
    assert seen == [(REPO, sandbox_run.Options(cases=("a.json", "b.json"), backend="analytic", reset=True))]


# ------------------------------------------------------------------ interrupted, incomplete or private


def test_an_interrupted_run_still_writes_metrics(worktree, env, limits, monkeypatch):
    def interrupt(*_args):
        raise KeyboardInterrupt

    monkeypatch.setattr(sandbox_run, "run_cases", interrupt)
    metrics = run(worktree, env, limits)
    assert (metrics["status"], metrics["reason"]) == ("failed", "interrupted")


def test_a_termination_signal_unwinds_like_an_interrupt(monkeypatch):
    """Without this, SIGTERM would skip the cleanup and leave the cases running."""
    before = signal.getsignal(signal.SIGTERM)
    monkeypatch.setattr(sandbox_run, "run", lambda *_args: signal.raise_signal(signal.SIGTERM))
    try:
        with pytest.raises(KeyboardInterrupt):
            sandbox_run.main([])
    finally:
        signal.signal(signal.SIGTERM, before)


def test_metrics_are_written_before_the_next_sandbox_may_start(worktree, env, limits, monkeypatch):
    write, busy = sandbox_run.write_metrics, []

    def try_to_start():
        try:
            with sandbox_env.os_mutex(limits.mutex_name, 0):
                busy.append(False)
        except sandbox_env.MutexBusyError:
            busy.append(True)

    def checked_write(*args):
        other = threading.Thread(target=try_to_start)
        other.start()
        other.join()
        write(*args)

    monkeypatch.setattr(sandbox_run, "write_metrics", checked_write)
    assert run(worktree, env, limits)["status"] == "passed"
    assert busy == [True]


def test_cases_passed_is_unknown_when_no_case_finished(worktree, env, limits):
    case = add_case(worktree, "slow", sleep=20)
    target = run(worktree, env, replace(limits, deadline_sec=0.5), case)["targets"]["cases_passed"]
    assert (target["value"], target["passed"], target["reason"]) == (None, None, "no case finished")


def test_a_read_error_does_not_put_a_machine_path_in_metrics(worktree, env, limits, monkeypatch):
    def refuse(path):
        raise sandbox_env.SandboxEnvError(f"cannot read {path}")

    monkeypatch.setattr(sandbox_run, "read_json_object", refuse)
    metrics = run(worktree, env, limits)  # metrics_of() checks that no path is in it
    assert metrics["cases"][0]["problem"] == "report.json is unreadable or incomplete"
