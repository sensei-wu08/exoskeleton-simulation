"""Run griplab cases in a guarded sandbox and write .sandbox/artifacts/metrics.json.

Usage: python scripts/sandbox_run.py [--reset] [--backend auto|analytic|opensim] [--case PATH ...]

Guards (skipped when CI=true): one sandbox at a time on this PC, and at least 2048 MB of free RAM.
Limits (always on): 5 minutes in total and 500 MB in .sandbox/. Every process a case starts is
killed when the run ends, however it ends.

Exit codes: 0 passed, 1 failed, 75 deferred (try again later), 124 timeout, 125 size limit.
metrics.json carries the same code. It is written for every outcome except two: a command-line usage
error (exit 2), and a .sandbox that is a link, because writing there could leave the worktree.
Standard library only.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import time
import traceback
from collections.abc import Generator, Mapping, Sequence
from contextlib import contextmanager, suppress
from dataclasses import dataclass, field
from pathlib import Path
from typing import cast

from sandbox_env import (
    REPO_ROOT,
    GriplabPaths,
    MutexBusyError,
    SandboxEnvError,
    as_object,
    atomic_write_text,
    is_ci,
    os_mutex,
    read_json_object,
    resolve_griplab_paths,
)

OPENSIM_CASES = (
    "cases/first_case_pip_synthetic.json",
    "cases/first_case_pip_sweep.json",
    "cases/first_case_coupled_synthetic.json",
)
ANALYTIC_CASE = "tests/fixtures/analytic_case.json"
REFERENCE_MAX_NM = 1e-10

EXIT_CODES = {"passed": 0, "failed": 1, "deferred": 75, "timeout": 124, "size_limit": 125}

SANDBOX = ".sandbox"
RESET_FOLDERS = ("tmp", "data", "artifacts")
ARTIFACTS = f"{SANDBOX}/artifacts"
METRICS = f"{ARTIFACTS}/metrics.json"
TRACEBACK = f"{ARTIFACTS}/traceback.txt"

_MIB = 2**20
_MAX_PARALLEL = 3
_POLL_SEC = 0.05
_TRACEBACK_LINES = 500
_TRACEBACK_BYTES = 100 * 1024


@dataclass(frozen=True)
class Limits:
    deadline_sec: float = 300
    max_bytes: int = 500 * _MIB
    size_check_sec: float = 5
    min_free_mb: int = 2048
    mutex_name: str = "orca-ai-os-heavy-sandbox"


@dataclass(frozen=True)
class Options:
    cases: tuple[str, ...] = ()
    backend: str = "auto"
    reset: bool = False


class StopRunError(Exception):
    """Ends the run early. ``reason`` goes in metrics.json, so it holds no path; ``detail`` may."""

    def __init__(self, status: str, reason: str, detail: str = "") -> None:
        super().__init__(reason)
        self.status = status
        self.reason = reason
        self.detail = detail


@dataclass
class CaseResult:
    case: str  # repo-relative POSIX path
    exit_code: int | None = None  # None: did not finish
    problem: str | None = None
    reference_max_abs_diff_nm: float | None = None  # None: nothing was compared
    files: list[str] = field(default_factory=list[str])

    @property
    def stem(self) -> str:
        return Path(self.case).stem

    @property
    def log(self) -> str:
        return f"{ARTIFACTS}/logs/{self.stem}.log"

    @property
    def passed(self) -> bool:
        return self.exit_code == 0 and self.problem is None


@dataclass
class Record:
    """What is known about the run so far; it becomes metrics.json whatever happens."""

    status: str = "failed"
    reason: str | None = None
    detail: str = ""
    backend: str | None = None
    backend_reason: str | None = None
    results: list[CaseResult] = field(default_factory=list[CaseResult])


# ------------------------------------------------------------------ process tree

if sys.platform == "win32":
    import ctypes
    from ctypes import wintypes
    from typing import ClassVar

    _CREATE_SUSPENDED = 0x4
    _PROCESS_ACCESS = 0x1 | 0x100 | 0x800  # terminate, set quota (job assignment), suspend/resume
    _EXTENDED_LIMIT_INFORMATION = 9
    _KILL_ON_JOB_CLOSE = 0x2000

    class _BasicLimits(ctypes.Structure):
        _fields_: ClassVar = [
            ("PerProcessUserTimeLimit", ctypes.c_int64),
            ("PerJobUserTimeLimit", ctypes.c_int64),
            ("LimitFlags", wintypes.DWORD),
            ("MinimumWorkingSetSize", ctypes.c_size_t),
            ("MaximumWorkingSetSize", ctypes.c_size_t),
            ("ActiveProcessLimit", wintypes.DWORD),
            ("Affinity", ctypes.c_size_t),
            ("PriorityClass", wintypes.DWORD),
            ("SchedulingClass", wintypes.DWORD),
        ]

    class _ExtendedLimits(ctypes.Structure):
        _fields_: ClassVar = [
            ("BasicLimitInformation", _BasicLimits),
            ("IoInfo", ctypes.c_uint64 * 6),
            ("ProcessMemoryLimit", ctypes.c_size_t),
            ("JobMemoryLimit", ctypes.c_size_t),
            ("PeakProcessMemoryUsed", ctypes.c_size_t),
            ("PeakJobMemoryUsed", ctypes.c_size_t),
        ]

    class _MemoryStatus(ctypes.Structure):
        _fields_: ClassVar = [
            ("dwLength", wintypes.DWORD),
            ("dwMemoryLoad", wintypes.DWORD),
            ("ullTotalPhys", ctypes.c_uint64),
            ("ullAvailPhys", ctypes.c_uint64),
            ("rest", ctypes.c_uint64 * 5),
        ]

    _kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
    _kernel32.CreateJobObjectW.argtypes = [wintypes.LPVOID, wintypes.LPCWSTR]
    _kernel32.CreateJobObjectW.restype = wintypes.HANDLE
    _kernel32.SetInformationJobObject.argtypes = [wintypes.HANDLE, ctypes.c_int, wintypes.LPVOID, wintypes.DWORD]
    _kernel32.AssignProcessToJobObject.argtypes = [wintypes.HANDLE, wintypes.HANDLE]
    _kernel32.TerminateJobObject.argtypes = [wintypes.HANDLE, wintypes.UINT]
    _kernel32.OpenProcess.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.DWORD]
    _kernel32.OpenProcess.restype = wintypes.HANDLE
    _kernel32.CloseHandle.argtypes = [wintypes.HANDLE]
    _ntdll = ctypes.WinDLL("ntdll")
    _ntdll.NtResumeProcess.argtypes = [wintypes.HANDLE]
    _ntdll.NtResumeProcess.restype = ctypes.c_long

    def _require(result: int) -> int:
        if not result:
            raise ctypes.WinError(ctypes.get_last_error())
        return result

    class _Containment:
        """A job object: Windows kills everything in it when the handle closes, even if we die."""

        popen_flags = _CREATE_SUSPENDED

        def __init__(self) -> None:
            self._job = _require(_kernel32.CreateJobObjectW(None, None))
            limits = _ExtendedLimits()
            limits.BasicLimitInformation.LimitFlags = _KILL_ON_JOB_CLOSE
            size = ctypes.sizeof(limits)
            _require(
                _kernel32.SetInformationJobObject(self._job, _EXTENDED_LIMIT_INFORMATION, ctypes.byref(limits), size)
            )

        def adopt(self, pid: int) -> None:
            """The process starts suspended, so it is in the job before it can start another."""
            handle = _require(_kernel32.OpenProcess(_PROCESS_ACCESS, False, pid))
            try:
                _require(_kernel32.AssignProcessToJobObject(self._job, handle))
                if _ntdll.NtResumeProcess(handle) < 0:
                    raise OSError("cannot resume the case process")
            finally:
                _kernel32.CloseHandle(handle)

        def kill(self) -> None:
            _kernel32.TerminateJobObject(self._job, 1)
            _kernel32.CloseHandle(self._job)

    def free_ram_mb() -> int | None:
        status = _MemoryStatus()
        status.dwLength = ctypes.sizeof(status)
        _require(_kernel32.GlobalMemoryStatusEx(ctypes.byref(status)))
        return status.ullAvailPhys // _MIB

else:

    class _Containment:
        """Each case leads its own session, so its process group can be killed as one."""

        popen_flags = 0

        def __init__(self) -> None:
            self._groups: list[int] = []

        def adopt(self, pid: int) -> None:
            self._groups.append(pid)

        def kill(self) -> None:
            for group in self._groups:
                with suppress(ProcessLookupError):
                    os.killpg(group, signal.SIGKILL)

    def free_ram_mb() -> int | None:
        """MemAvailable, or None where /proc/meminfo does not exist."""
        with suppress(FileNotFoundError):
            for line in Path("/proc/meminfo").read_text(encoding="ascii").splitlines():
                if line.startswith("MemAvailable:"):
                    return int(line.split()[1]) // 1024
        return None


class ProcessTree:
    """Starts processes and guarantees that they and their descendants are gone on exit."""

    def __init__(self) -> None:
        self._containment = _Containment()
        self._processes: list[subprocess.Popen[bytes]] = []

    def __enter__(self) -> ProcessTree:
        return self

    def __exit__(self, *_exc: object) -> None:
        self._containment.kill()
        for process in self._processes:
            process.wait()

    def spawn(self, argv: Sequence[str], cwd: Path, env: Mapping[str, str], log: Path) -> subprocess.Popen[bytes]:
        with log.open("wb") as stream:
            process = subprocess.Popen(  # noqa: S603 -- fixed argv: this repo's own CLI on checked paths
                argv,
                cwd=cwd,
                env=env,
                stdin=subprocess.DEVNULL,
                stdout=stream,
                stderr=subprocess.STDOUT,
                creationflags=_Containment.popen_flags,
                start_new_session=True,
            )
        try:
            self._containment.adopt(process.pid)
        except BaseException:
            process.kill()
            process.wait()
            raise
        self._processes.append(process)
        return process


# ------------------------------------------------------------------ guards and folders


def is_linked(root: Path, relative: str) -> bool:
    """Whether a folder is a symlink or junction, or otherwise lies outside the worktree."""
    path = root / relative
    return path.is_symlink() or path.is_junction() or not path.resolve().is_relative_to(root.resolve())


@contextmanager
def guards(env: Mapping[str, str], limits: Limits) -> Generator[None]:
    """Defer unless this is the only heavy sandbox on the PC and there is enough free RAM."""
    if is_ci(env):
        yield
        return
    try:
        with os_mutex(limits.mutex_name, 0):
            free = free_ram_mb()
            if free is None:
                print("sandbox: free RAM cannot be read on this system, so it was not checked", file=sys.stderr)
            elif free < limits.min_free_mb:
                raise StopRunError("deferred", f"free RAM is {free} MB, below {limits.min_free_mb} MB")
            yield
    except MutexBusyError:
        raise StopRunError("deferred", "another sandbox is running on this PC") from None


def prepare_folders(root: Path, *, reset: bool) -> None:
    for name in RESET_FOLDERS:
        relative = f"{SANDBOX}/{name}"
        if is_linked(root, relative):
            raise StopRunError("failed", f"{relative} is a link; refusing to use it")
        if reset and (root / relative).exists():
            shutil.rmtree(root / relative)
        (root / relative).mkdir(parents=True, exist_ok=True)
    (root / ARTIFACTS / "logs").mkdir(exist_ok=True)
    # A run that is killed from outside must not leave an older verdict behind.
    for relative in (METRICS, TRACEBACK):
        (root / relative).unlink(missing_ok=True)


def folder_bytes(folder: Path) -> int:
    total = 0
    for parent, _folders, files in os.walk(folder):
        for name in files:
            with suppress(OSError):  # a running case may delete it first
                total += os.lstat(os.path.join(parent, name)).st_size
    return total


# ------------------------------------------------------------------ choosing what to run


def child_environment(root: Path, env: Mapping[str, str], paths: GriplabPaths) -> dict[str, str]:
    temporary = str(root / SANDBOX / "tmp")
    child = {
        **env,
        "PYTHONPATH": str(root / "src"),  # this worktree's code, not an editable install's
        "TMP": temporary,
        "TEMP": temporary,
        "TMPDIR": temporary,
        "MPLBACKEND": "Agg",
    }
    if paths.model is not None:
        child["GRIPLAB_MODEL"] = str(paths.model)
    return child


def imports_opensim(python: str, root: Path, env: Mapping[str, str], deadline: float) -> bool:
    timeout = max(0.0, min(60.0, deadline - time.monotonic()))
    argv = [python, "-c", "import opensim"]
    try:
        done = subprocess.run(  # noqa: S603 -- fixed argv: the configured griplab Python
            argv, cwd=root, env=env, capture_output=True, timeout=timeout, check=False
        )
    except subprocess.TimeoutExpired:
        return False
    return done.returncode == 0


def choose_backend(requested: str, model: Path | None, *, importable: bool) -> tuple[str, str | None]:
    """The backend to use and, when auto settles for analytic, why."""
    if requested == "analytic":
        return "analytic", None
    if model is None:
        if requested == "opensim":
            raise StopRunError("failed", "--backend opensim needs a model, and none is configured")
        return "analytic", "no OpenSim model is configured"
    if requested == "auto" and not importable:
        return "analytic", "the griplab Python cannot import opensim"
    return "opensim", None


def resolve_cases(root: Path, names: Sequence[str]) -> list[CaseResult]:
    results: list[CaseResult] = []
    for name in names:
        path = (root / name).resolve()
        if not path.is_relative_to(root.resolve()) or not path.is_file():
            raise StopRunError("failed", "a --case is not a file inside the repository", f"--case {name}")
        results.append(CaseResult(path.relative_to(root.resolve()).as_posix()))
    if len({r.stem.lower() for r in results}) != len(results):
        raise StopRunError("failed", "two cases share a file name, so their results would mix")
    return results


# ------------------------------------------------------------------ running cases


def largest_reference_difference(report: Path) -> float | None:
    """The largest |difference| (N·m) any pose shows against the reference; None if none was compared.

    ``reference_comparison`` holds one pose's check only, so the poses are read as well.
    """
    data = read_json_object(report)
    poses = data.get("poses")
    if not isinstance(poses, list):
        raise SandboxEnvError("report.json has no list of poses")
    checks = [as_object(p, "report.json pose").get("reference_check") for p in cast("list[object]", poses)]
    if data.get("reference_comparison") is not None:
        checks.append(as_object(data["reference_comparison"], "reference_comparison").get("check"))
    values: list[float] = []
    for check in checks:
        value = None if check is None else as_object(check, "reference check").get("value")
        if value is None:
            continue
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise SandboxEnvError("report.json has a reference difference that is not a finite number")
        values.append(abs(value))
    return max(values, default=None)


def collect_bundle(root: Path, result: CaseResult, older: set[Path]) -> None:
    """Read what this case wrote; bundles from earlier runs (``older``) are not its results."""
    out = root / ARTIFACTS / "runs" / result.stem
    bundles = sorted(set(out.glob("*")) - older)
    files = [p for b in bundles for p in sorted(b.rglob("*")) if p.is_file()]
    result.files = [p.relative_to(root).as_posix() for p in files]
    reports = [p for p in files if p.name == "report.json"]
    if not reports:
        result.problem = "no report.json was written"
        return
    try:
        differences = [largest_reference_difference(p) for p in reports]
    except SandboxEnvError as exc:
        print(f"sandbox: {result.case}: {exc}", file=sys.stderr)
        result.problem = "report.json is unreadable or incomplete"  # goes in metrics.json: no path
        return
    result.reference_max_abs_diff_nm = max((d for d in differences if d is not None), default=None)


def run_cases(
    root: Path,
    command: Sequence[str],
    results: Sequence[CaseResult],
    env: Mapping[str, str],
    limits: Limits,
    deadline: float,
) -> None:
    """Run every case, at most three at a time, filling in ``results``; stop at either limit."""
    runs = root / ARTIFACTS / "runs"
    older = {r.stem: set((runs / r.stem).glob("*")) for r in results}
    waiting = list(results)
    running: list[tuple[subprocess.Popen[bytes], CaseResult]] = []
    next_size_check = 0.0
    with ProcessTree() as tree:
        while waiting or running:
            while waiting and len(running) < _MAX_PARALLEL:
                result = waiting.pop(0)
                argv = [*command, result.case, "--out", str(runs / result.stem)]
                running.append((tree.spawn(argv, root, env, root / result.log), result))
            time.sleep(_POLL_SEC)
            for process, result in list(running):
                code = process.poll()
                if code is not None:
                    running.remove((process, result))
                    result.exit_code = code
                    collect_bundle(root, result, older[result.stem])
            finished = not (waiting or running)
            if not finished and time.monotonic() >= deadline:
                raise StopRunError("timeout", f"the run passed its {limits.deadline_sec:g} s limit")
            if finished or time.monotonic() >= next_size_check:
                next_size_check = time.monotonic() + limits.size_check_sec
                if folder_bytes(root / SANDBOX) > limits.max_bytes:
                    raise StopRunError("size_limit", f"{SANDBOX}/ passed its {limits.max_bytes / _MIB:g} MB limit")


def run_sandbox(root: Path, options: Options, env: Mapping[str, str], limits: Limits, record: Record) -> None:
    """Everything after the guards: prepare, choose the backend, run the cases, judge them."""
    deadline = time.monotonic() + limits.deadline_sec
    prepare_folders(root, reset=options.reset)
    try:
        paths = resolve_griplab_paths(env)
    except SandboxEnvError as exc:
        raise StopRunError("failed", "machine-local configuration is unusable; see traceback.txt", str(exc)) from exc
    python = str(paths.python or sys.executable)
    child_env = child_environment(root, env, paths)
    importable = (
        options.backend == "auto" and paths.model is not None and imports_opensim(python, root, child_env, deadline)
    )
    record.backend, record.backend_reason = choose_backend(options.backend, paths.model, importable=importable)
    defaults = OPENSIM_CASES if record.backend == "opensim" else (ANALYTIC_CASE,)
    record.results = resolve_cases(root, options.cases or defaults)
    command = [python, "-m", "griplab.cli", "run", "--backend", record.backend]
    run_cases(root, command, record.results, child_env, limits, deadline)
    needs_reference = record.backend == "opensim" and not options.cases
    record.status, record.reason = judge(record.results, needs_reference=needs_reference)


# ------------------------------------------------------------------ verdict and metrics


def reference_value(results: Sequence[CaseResult]) -> float | None:
    values = [r.reference_max_abs_diff_nm for r in results if r.reference_max_abs_diff_nm is not None]
    return max(values, default=None)


def judge(results: Sequence[CaseResult], *, needs_reference: bool) -> tuple[str, str | None]:
    failed = [r.case for r in results if not r.passed]
    if failed:
        return "failed", "failed cases: " + ", ".join(failed)
    difference = reference_value(results)
    if difference is None and needs_reference:
        return "failed", "the default OpenSim cases compared nothing with the reference"
    if difference is not None and difference > REFERENCE_MAX_NM:
        return "failed", f"the reference difference {difference:g} N·m is over {REFERENCE_MAX_NM:g} N·m"
    return "passed", None


def build_targets(record: Record) -> dict[str, object]:
    """Each target with its value and verdict. Unknown is null with a reason, never 0 or passed."""
    results = record.results
    finished = any(r.exit_code is not None for r in results)
    n_passed = sum(r.passed for r in results)
    cases: dict[str, object] = {
        "value": n_passed if finished else None,
        "unit": "cases",
        "op": "==",
        "threshold": len(results) or None,
        "passed": n_passed == len(results) if finished else None,
    }
    difference = reference_value(results)
    within = None if difference is None else difference <= REFERENCE_MAX_NM
    reason = None
    if not finished:
        cases["reason"] = reason = "no case finished"
    elif difference is None:
        reason = "no case compared its torques with the reference"
    elif within and n_passed != len(results):
        within, reason = None, "not every case passed, so this value may be incomplete"
    reference: dict[str, object] = {
        "value": difference,
        "unit": "N·m",
        "op": "<=",
        "threshold": REFERENCE_MAX_NM,
        "passed": within,
    }
    if reason is not None:
        reference["reason"] = reason
    return {"reference_regression_max_nm": reference, "cases_passed": cases}


def git_sha(root: Path, env: Mapping[str, str]) -> tuple[str | None, str | None]:
    """HEAD, or None with the reason."""
    git = shutil.which("git", path=env.get("PATH"))
    if git is None:
        return None, "git is not on PATH"
    argv = [git, "rev-parse", "--verify", "HEAD"]
    try:
        done = subprocess.run(  # noqa: S603 -- fixed argv
            argv, cwd=root, env=env, capture_output=True, text=True, timeout=10, check=False
        )
    except (OSError, subprocess.TimeoutExpired):
        return None, "git did not answer"
    if done.returncode != 0:
        return None, "not a git repository with a commit"
    return done.stdout.strip(), None


def tail_text(text: str) -> str:
    """The last 500 lines, and at most 100 KB of them."""
    tail = "\n".join(text.splitlines()[-_TRACEBACK_LINES:]) + "\n"
    return tail.encode("utf-8")[-_TRACEBACK_BYTES:].decode("utf-8", errors="ignore")


def failure_text(root: Path, record: Record) -> str:
    """The logs of the cases that did not pass, then the reason last so that the tail keeps it."""
    parts: list[str] = []
    for result in record.results:
        log = root / result.log
        if result.passed or not log.is_file():
            continue
        with log.open("rb") as stream:
            stream.seek(max(0, log.stat().st_size - _TRACEBACK_BYTES))
            text = stream.read().decode("utf-8", errors="replace")
        note = result.problem or "see its output"
        parts.append(f"--- {result.case}: exit code {result.exit_code}, {note}\n{text}")
    parts.append(f"--- {record.status}: {record.reason}\n{record.detail}")
    return tail_text("\n".join(parts))


def write_metrics(root: Path, env: Mapping[str, str], record: Record, duration_sec: float) -> None:
    artifacts = [f for r in record.results for f in (r.log, *r.files)]
    if record.status in {"passed", "deferred"}:
        (root / TRACEBACK).unlink(missing_ok=True)
    else:
        atomic_write_text(root / TRACEBACK, failure_text(root, record))
        artifacts.append(TRACEBACK)
    sha, sha_reason = git_sha(root, env)
    metrics = {
        "schema_version": 1,
        "git_sha": sha,
        "git_sha_reason": sha_reason,
        "backend": record.backend,
        "backend_reason": record.backend_reason,
        "status": record.status,
        "exit_code": EXIT_CODES[record.status],
        "reason": record.reason,
        "duration_sec": round(duration_sec, 3),
        "targets": build_targets(record),
        "cases": [
            {
                "case": r.case,
                "exit_code": r.exit_code,
                "problem": r.problem,
                "reference_max_abs_diff_nm": r.reference_max_abs_diff_nm,
            }
            for r in record.results
        ],
        "artifacts": sorted([METRICS, *(f for f in artifacts if (root / f).is_file())]),
    }
    atomic_write_text(root / METRICS, json.dumps(metrics, indent=2, ensure_ascii=False, allow_nan=False) + "\n")


@contextmanager
def recorded(record: Record) -> Generator[None]:
    """Turn whatever ends the block early into the record's status and reason."""
    try:
        yield
    except StopRunError as exc:
        record.status, record.reason, record.detail = exc.status, exc.reason, exc.detail
    except KeyboardInterrupt:
        record.status, record.reason = "failed", "interrupted"
    except Exception as exc:  # noqa: BLE001 -- top-level harness: every failure must reach metrics.json
        record.status = "failed"
        record.reason = f"unexpected {type(exc).__name__}; see traceback.txt"
        record.detail = traceback.format_exc()


def run(root: Path, options: Options, env: Mapping[str, str], limits: Limits) -> int:
    """Run the sandbox in ``root``, write its metrics and return the exit code."""
    started, written = time.monotonic(), False
    if is_linked(root, SANDBOX) or is_linked(root, ARTIFACTS):
        print(f"sandbox: {ARTIFACTS} is reached through a link; metrics.json was not written", file=sys.stderr)
        return EXIT_CODES["failed"]
    (root / ARTIFACTS).mkdir(parents=True, exist_ok=True)
    record = Record()
    with recorded(record), guards(env, limits):
        with recorded(record):
            run_sandbox(root, options, env, limits, record)
        # Still holding the lock: the next sandbox in this worktree may reset these files.
        write_metrics(root, env, record, time.monotonic() - started)
        written = True
    if not written:  # deferred, or a guard itself failed
        write_metrics(root, env, record, time.monotonic() - started)
    suffix = f": {record.reason}" if record.reason else ""
    print(f"sandbox: {record.status} ({record.backend or 'no backend'}){suffix}")
    print(f"metrics: {METRICS}")
    return EXIT_CODES[record.status]


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Run griplab cases in a guarded sandbox.")
    parser.add_argument("--reset", action="store_true", help="empty .sandbox/{tmp,data,artifacts} first")
    parser.add_argument("--backend", choices=("auto", "analytic", "opensim"), default="auto")
    parser.add_argument("--case", action="append", default=[], metavar="PATH", help="repeatable; repo-relative")
    args = parser.parse_args(argv)
    options = Options(cases=tuple(args.case), backend=args.backend, reset=args.reset)
    # Being told to stop must unwind like Ctrl-C, so that the cases are killed too.
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    return run(REPO_ROOT, options, os.environ, Limits())


if __name__ == "__main__":
    sys.exit(main())
