"""Test helpers shared by more than one test module (one copy each)."""
import functools
import json
import subprocess
import sys
import time
from pathlib import Path

import pytest

from griplab import cli
from griplab.core.analytic import PlanarFinger
from griplab.core.states import GripLabError, Reason, Source
from griplab.osim import environment


@pytest.fixture(scope="module")
def cache_git_identity():
    """One ``git`` call per argument list in a module, not two subprocesses per run. Import it and
    name it in ``pytestmark``, only where no test changes the repository or patches ``_git``."""
    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(environment, "_git", functools.cache(environment._git))
        yield


def alive(pid: int) -> bool:
    if sys.platform == "win32":
        out = subprocess.run(["tasklist", "/FI", f"PID eq {pid}", "/NH"], capture_output=True, text=True, check=True)
        return str(pid) in out.stdout.split()
    try:
        # A killed orphan can stay a zombie until init reaps it; a zombie is dead.
        return Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[0] != "Z"
    except FileNotFoundError:
        return False


def assert_dies(pid: int, seconds: float = 5) -> None:
    give_up = time.monotonic() + seconds
    while alive(pid) and time.monotonic() < give_up:
        time.sleep(0.1)
    assert not alive(pid)


class ComputedFinger(PlanarFinger):
    """The analytic finger, but labelled as a computed backend (tests the source labels)."""

    source = Source.COMPUTED


class BoomFinger(PlanarFinger):
    """Raises `exc` on the `on_call`-th pipeline pose call (1-based).

    Only calls with check_range=True count: those are the pipeline's own pose calls, not
    the finite-difference ones.
    """

    def __init__(self, exc, on_call):
        super().__init__()
        self._exc, self._on_call, self._calls = exc, on_call, 0

    def set_pose(self, values_rad, *, check_range=True):
        if check_range:
            self._calls += 1
            if self._calls == self._on_call:
                raise self._exc
        return super().set_pose(values_rad, check_range=check_range)


class PoseCountingFinger(PlanarFinger):
    """The analytic finger that counts its set_pose calls (to prove a step never sets a pose)."""

    def __init__(self):
        super().__init__()
        self.set_pose_calls = 0

    def set_pose(self, values_rad, *, check_range=True):
        self.set_pose_calls += 1
        return super().set_pose(values_rad, check_range=check_range)


class SkewedJacobianFinger(PlanarFinger):
    """R comes from the point Jacobians, dL/dq from the positions: scaling the Jacobians by 1 %
    makes the two disagree, so every R-versus-dL/dq cross-check fails."""

    def point_jacobian(self, body, local, coordinates, step):
        return super().point_jacobian(body, local, coordinates, step) * 1.01


def set_dotted(raw: dict, overrides: dict) -> dict:
    """Set raw["a"]["b"] = value for each {"a.b": value}; returns raw."""
    for dotted, value in overrides.items():
        node = raw
        *parents, last = dotted.split(".")
        for key in parents:
            node = node[key]
        node[last] = value
    return raw


def refuse_comparison(monkeypatch, message="boom"):
    """Make the pipeline's candidate comparison raise INVALID_INPUT(message)."""
    import griplab.pipeline as pipeline

    def refuse(summaries):
        raise GripLabError(Reason.INVALID_INPUT, message, "summaries")

    monkeypatch.setattr(pipeline, "compare_candidates", refuse)


def run_cli_analytic(tmp_path, raw, name, capsys):
    """Write `raw` as a case, run the CLI on the analytic backend, return (exit code, stdout lines)."""
    case = tmp_path / f"{name}.json"
    case.write_text(json.dumps(raw))
    code = cli.main(["run", str(case), "--out", str(tmp_path / f"out-{name}"), "--backend", "analytic"])
    return code, capsys.readouterr().out.splitlines()
