"""Sampling sensitivity: run a case at its own pose step and at a finer one, and compare (G8.7).

The force a linear actuator must supply is ``tau / R``, so it peaks sharply where the
transmission ``R`` is near zero. A coarse pose grid can step right over that peak. This runs the
case twice, the second time with ``refine_pose_range(pose_range, factor)``, and reports what the
finer run saw that the coarser one missed. A finer grid is still a set of discrete samples: no
change here does not prove that nothing lies between the poses.

``run_report`` writes the whole sensitivity report: a numerical section (derivative
step, pose-sampling refinement, residual and near-zero-R thresholds) and a physical-assumption
section (attachment points, load magnitude and direction, contact point). Every number in it comes
from a pipeline run made while the report is written. A run that fails is shown as text with its
reason; an unknown is shown as text, never as a number.
"""

from __future__ import annotations

import contextlib
import dataclasses
import math
import multiprocessing
import os
import threading
from collections import Counter
from collections.abc import Callable, Generator, Mapping, Sequence
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path

from griplab import REPO_ROOT
from griplab.core.backend import KinematicsBackend
from griplab.core.case import Case, load_case, parse_case, strict_json_loads
from griplab.core.compare import compare_runs, peak_force_N, refine_pose_range
from griplab.core.states import GripLabError, Reason, Source
from griplab.core.sweep import SAMPLING_NOTE
from griplab.pipeline import feasibility_source, hardware_label, mount_label, run_pipeline
from griplab.reference import refuse_protected_output
from griplab.results import RunResult


@dataclass(frozen=True)
class SamplingSensitivity:
    """The coarse and fine runs, and ``changes`` (``compare_runs(coarse, fine)``)."""

    factor: int
    n_coarse_poses: int
    n_fine_poses: int
    changes: dict[str, dict]
    note: str
    coarse: RunResult
    fine: RunResult


def sampling_sensitivity(
    case: Case,
    backend_factory: Callable[[], KinematicsBackend],
    factor: int = 2,
) -> SamplingSensitivity:
    """Run ``case`` as written and again ``factor`` times more finely sampled.

    ``backend_factory`` is called once per run, so each run gets its own backend. The refined
    case takes the coarse case's already-resolved ``model`` reference, so a relative model path
    is resolved the same way for both runs. The case is not modified.
    Raises GripLabError(MISSING_FIELD, ``pose_range``) when the case has no pose range, and
    GripLabError(INVALID_INPUT) for a bad factor, both before anything runs; and
    GripLabError(CANCELLED) when a run is interrupted.
    """
    return _sampling_sensitivity(case, backend_factory, factor)


def _run(case: Case, backend: KinematicsBackend) -> RunResult:
    """``run_pipeline``, except that an interrupted run raises: part of a run is nothing to compare."""
    run = run_pipeline(case, backend)
    if Reason.CANCELLED.value in run.logs:
        raise GripLabError(Reason.CANCELLED, "interrupted")
    return run


def _sampling_sensitivity(
    case: Case,
    backend_factory: Callable[[], KinematicsBackend],
    factor: int = 2,
    *,
    coarse: RunResult | None = None,
    fine: RunResult | None = None,
) -> SamplingSensitivity:
    """``sampling_sensitivity``, taking already-made runs of ``case`` (``coarse``) and of its refined
    case (``fine``)."""
    if case.scope.solver == "coupled":
        raise GripLabError(
            Reason.UNSUPPORTED_SCOPE,
            "sampling sensitivity compares candidates one by one; it is not available for "
            "solver 'coupled' (a coupled set is solved together)",
            "scope.solver",
        )
    if case.pose_range is None:
        raise GripLabError(Reason.MISSING_FIELD, "the case has no pose_range to refine", "pose_range")
    fine_case = _refined(case, factor)
    if coarse is None:
        coarse = _run(case, backend_factory())
    if fine is None:
        fine = _run(fine_case, backend_factory())
    return SamplingSensitivity(
        factor=factor,
        n_coarse_poses=len(case.poses),
        n_fine_poses=len(fine_case.poses),
        changes=compare_runs(coarse, fine),
        note=f"{SAMPLING_NOTE}; a finer grid is still a sample, not proof that no peak is missed",
        coarse=coarse,
        fine=fine,
    )


def _refined(case: Case, factor: int) -> Case:
    raw = dict(case.raw)
    raw["pose_range"] = refine_pose_range(case.pose_range, factor)
    return dataclasses.replace(parse_case(raw), model=case.model)


# ------------------------------------------------------------------ repeated runs
#
# Several of the report's runs ask the backend exactly what an earlier run asked: a residual or
# near-zero-R override changes only how the answers are judged, and so does a ground-frame load's
# magnitude or direction. Such a run is answered from memory. An answer is reused only when the
# whole sequence of calls since the backend was made is the same, because OpenSim's assembler
# carries its history into later answers: reusing across sequences would change computed numbers.


class _Step:
    """One remembered call: its answer, and the calls that have followed it."""

    def __init__(self, answer=None):
        self.answer = answer
        self.next: dict[tuple, _Step] = {}


class _ReplayBackend:
    """A backend that answers from ``root`` while its calls repeat a remembered sequence.

    The wrapped backend is left alone until the sequence does something new; it is then given
    every call it was spared, in order, so it stands where it would have stood. An error is never
    remembered. Only the protocol's methods exist here: the wrapped backend may lag behind.
    """

    def __init__(self, inner: KinematicsBackend, root: _Step):
        self._inner = inner
        self._step: _Step | None = root  # None after an error: every call goes straight through
        self._spared: list[tuple[_Step, str, tuple, dict]] = []
        self._states: dict[_Step, object] = {}  # the wrapped backend's saved states

        self.source = inner.source
        self.independent_coordinates = inner.independent_coordinates
        self.coordinate_range = inner.coordinate_range
        self.has_body = inner.has_body
        self.body_names = inner.body_names

    def _run(self, step: _Step | None, method: str, args: tuple, kwargs: dict):
        if method == "restore_state":
            args = (self._states[args[0]],)
        answer = getattr(self._inner, method)(*args, **kwargs)
        if method == "save_state":
            self._states[step] = answer
            return step  # the caller holds the step, which a replayed run can also give
        return answer

    def _call(self, key: tuple, method: str, *args, **kwargs):
        here = self._step
        step = None if here is None else here.next.get((method, *key))
        if step is not None:
            self._spared.append((step, method, args, kwargs))
            self._step = step
        else:
            step = _Step()
            self._step = None
            for spared in self._spared:
                self._run(*spared)
            self._spared.clear()
            step.answer = self._run(step, method, args, kwargs)
            if here is not None:
                here.next[(method, *key)] = step
                self._step = step
        answer = step.answer
        return answer.copy() if hasattr(answer, "copy") else answer

    def set_pose(self, values_rad, *, check_range: bool = True):
        key = (tuple(values_rad.items()), check_range)
        return self._call(key, "set_pose", dict(values_rad), check_range=check_range)

    def current_pose(self):
        return self._call((), "current_pose")

    def save_state(self):
        return self._call((), "save_state")

    def restore_state(self, state) -> None:
        self._call((state,), "restore_state", state)

    def point_in_ground(self, body, local):
        key = (body, tuple(local))
        return self._call(key, "point_in_ground", *key)

    def vector_to_ground(self, frame, vec):
        if frame == "ground":  # handed back unchanged without touching the model
            return self._inner.vector_to_ground(frame, vec)
        key = (frame, tuple(vec))
        return self._call(key, "vector_to_ground", *key)

    def point_jacobian(self, body, local, coordinates, step):
        key = (body, tuple(local), tuple(coordinates), step)
        return self._call(key, "point_jacobian", *key)


def _replaying(factory: Callable[[], KinematicsBackend]) -> Callable[[], KinematicsBackend]:
    """``factory``, with every backend it makes sharing one memory of call sequences."""
    root = _Step()
    return lambda: _ReplayBackend(factory(), root)


# ====================================================================== the report

# A reported quantity: a number, or text saying why there is none ("unknown (...)", "failed (...)").
Q = float | str

BACKENDS = ("opensim", "analytic")
DERIVATIVE_STEPS_RAD = (1e-4, 1e-5, 5e-6, 1e-6, 1e-7)
RESIDUAL_TOLERANCES_NM = (1e-8, 1e-6, 1e-4)
NEAR_ZERO_R_M_PER_RAD = (1e-8, 1e-6, 1e-4)
REFINEMENT_FACTORS = (2, 4)
POSITION_STEP_M = 1e-3
LOAD_SCALES = (0.5, 2.0)
LOAD_ROTATION_DEG = (10.0, -10.0)
AXES = ("x", "y", "z")

SINGLE_CASE = "cases/first_case_pip_synthetic.json"
SWEEP_CASE = "cases/first_case_pip_sweep.json"
ANALYTIC_CASE = "tests/fixtures/analytic_case.json"

Row = tuple[str, str, str, str, str, str]  # input, output, value, change, relative change, note
TABLE_HEAD = "| Input | Output | Value | Change | Relative change | Note |"
TABLE_RULE = "| --- | --- | --- | --- | --- | --- |"

_OUTPUT_NAMES = {
    "holding": lambda coord: f"{coord} holding torque (N·m)",
    "R": lambda coord: f"actuator transmission R at {coord} (m/rad)",
    "force": lambda coord: "required actuator force (N)",
}


def _failed(reason: Reason, message: str | None) -> str:
    return f"failed ({reason.value}): {message}"


def _cell(text: str) -> str:
    """Text that is safe inside a markdown table cell."""
    return " ".join(text.replace("|", "/").split())


def _fmt(q: Q) -> str:
    if isinstance(q, str):
        return q
    if not math.isfinite(q):
        return "unknown (not a finite number)"
    return f"{q + 0.0:.6g}"  # + 0.0 turns -0.0 into 0.0


def _change_cells(base: Q, value: Q) -> tuple[str, str]:
    """``(change, relative change = change / base in %)`` as text. Text in, or a zero base, gives a
    text marker, never a number."""
    if isinstance(base, str) or isinstance(value, str):
        return "n/a", "unknown (the base or the value is unavailable)"
    if not (math.isfinite(base) and math.isfinite(value)):
        return "n/a", "unknown (not a finite number)"
    change = value - base
    if base == 0:
        return _fmt(change), "n/a (base 0)"
    rel = 100.0 * change / base  # change / base: a negative base (a pull) that grows reads as +
    if not math.isfinite(rel):
        return _fmt(change), "unknown (not representable)"
    return _fmt(change), f"{rel + 0.0:.4g} %"


@dataclass(frozen=True)
class _Probe:
    """The outputs of one single-pose run, each a number or text saying why there is none."""

    holding_Nm: Q
    assist_Nm: Q
    R: Q
    force_N: Q
    notes: dict[str, str]  # per output ("holding", "R", "force")

    def value(self, output: str) -> Q:
        return {"holding": self.holding_Nm, "R": self.R, "force": self.force_N}[output]


def _probe(case: Case, factory: Callable[[], KinematicsBackend]) -> _Probe:
    """Run a single-pose case with a fresh backend and read the first target coordinate's holding
    torque, the first candidate's transmission R there and its required force.

    Failures are data in the run, not exceptions: they come back as text carrying the reason."""
    run = _run(case, factory())
    pose = run.poses[0] if run.poses else None
    if pose is None or pose.error is not None:
        why = (
            _failed(pose.error, pose.message)
            if pose is not None
            else "failed (no pose ran): " + ("; ".join(run.logs) or "no reason recorded")
        )
        return _Probe(why, why, why, why, {})
    coord = case.scope.target_coordinates[0]
    d = pose.demand
    if d.holding_Nm is None:
        holding = assist = f"unknown ({d.reason.value})"
    else:
        holding = d.holding_Nm[d.coordinate_order.index(coord)]
        assist = d.assistance_Nm[d.target_coordinates.index(coord)]
        if assist is None:
            assist = f"unknown ({d.reason.value})"
    step = d.step_check
    notes = {
        "holding": f"derivative-step check {step.outcome.value}"
        + (
            ""
            if step.value is None
            else f" (over all demand coordinates, {step.message or 'worst element'}; torque "
            f"difference {step.value:.3g} ≤ its allowance {step.threshold:.3g} N·m)"
        )
    }
    cr = pose.candidates[0] if pose.candidates else None
    if cr is None:
        why = "unknown (the candidate produced no result)"
        return _Probe(holding, assist, why, why, notes)
    if cr.error is not None:
        why = _failed(cr.error, cr.message)
        return _Probe(holding, assist, why, why, notes)
    sol = cr.solution
    if sol is None:
        why = "unknown (no solution)"
        return _Probe(holding, assist, why, why, notes)
    notes["R"] = f"R vs dL/dq check {cr.geometry.cross_check.outcome.value}"
    if sol.force_N is None:
        reason = "reason not recorded" if sol.reason is None else sol.reason.value
        force: Q = f"unknown ({reason})"
        notes["force"] = f"{cr.feasibility.value}; {cr.verdict}"
    else:
        force = sol.force_N
        notes["force"] = f"{sol.direction}; {cr.verdict}"
    return _Probe(holding, assist, sol.transmission_m_per_rad, force, notes)


def _rows(
    label: str, base: _Probe, probe: _Probe, coord: str, outputs: Sequence[str] = ("holding", "R")
) -> list[Row]:
    rows = []
    for out in outputs:
        change, rel = _change_cells(base.value(out), probe.value(out))
        rows.append(
            (label, _OUTPUT_NAMES[out](coord), _fmt(probe.value(out)), change, rel, probe.notes.get(out, ""))
        )
    return rows


def _base_rows(base: _Probe, coord: str, outputs: Sequence[str]) -> list[Row]:
    return [
        ("default (base)", _OUTPUT_NAMES[o](coord), _fmt(base.value(o)), "-", "-", base.notes.get(o, ""))
        for o in outputs
    ]


def _table(rows: Sequence[Row]) -> list[str]:
    return [TABLE_HEAD, TABLE_RULE, *("| " + " | ".join(_cell(c) for c in r) + " |" for r in rows)]


# ------------------------------------------------------------------ case construction


def _analytic_raw() -> dict:
    """The analytic fixture case as a fresh dict."""
    text = (REPO_ROOT / ANALYTIC_CASE).read_text(encoding="utf-8-sig")
    return strict_json_loads(text)


def _analytic_sweep_raw() -> dict:
    """The analytic case plus PIP_flex 0-90 deg in 5 deg steps, from the base pose ``ref``."""
    raw = _analytic_raw()
    raw["pose_range"] = {
        "base": "ref",
        "mode": "independent_grid",
        "vary": {"PIP_flex": {"start": 0, "stop": 90, "step": 5, "unit": "deg"}},
    }
    return raw


def _with_tolerances(case: Case, **changes) -> Case:
    return dataclasses.replace(case, tolerances=dataclasses.replace(case.tolerances, **changes))


def _shift(point: tuple, axis: int, delta: float) -> tuple[float, float, float]:
    moved = list(point)
    moved[axis] += delta
    return (moved[0], moved[1], moved[2])


def _with_attachment(case: Case, end: str, axis: int, delta: float) -> Case:
    """``case`` with the first candidate's attachment ``end`` ("A" or "B") moved along a local axis."""
    cand = case.candidates[0]
    field = end.lower()
    att = getattr(cand, field)
    moved = dataclasses.replace(att, point_local_m=_shift(att.point_local_m, axis, delta))
    return dataclasses.replace(
        case, candidates=(dataclasses.replace(cand, **{field: moved}), *case.candidates[1:])
    )


def _with_load(case: Case, **changes) -> Case:
    return dataclasses.replace(case, load=dataclasses.replace(case.load, **changes))


def _rotated_about_z(force: tuple, degrees: float) -> tuple[float, float, float]:
    c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
    return (force[0] * c - force[1] * s, force[0] * s + force[1] * c, force[2])


def _signed(value: float) -> str:
    return f"{value:+g}"


def _sign(value: int) -> str:
    return "+" if value > 0 else "-"


# ------------------------------------------------------------------ numerical section


def _derivative_step_section(case: Case, factory, base: _Probe) -> list[str]:
    coord = case.scope.target_coordinates[0]
    rows = _base_rows(base, coord, ("holding", "R"))
    for s in DERIVATIVE_STEPS_RAD:
        # the fine (second) step is the primary one; s = 5e-6 reproduces the default pair
        varied = _with_tolerances(case, steps_rad=(2 * s, s))
        rows += _rows(f"step {s:g} rad", base, _probe(varied, factory), coord)
    return [
        "### Derivative step",
        "",
        f"Case `{case.case_id}`, candidate `{case.candidates[0].id}`, one pose. A step value s is run as "
        "the pair (2s, s) rad: the fine step s is the one used for the demand and for the actuator R, "
        f"the coarse step 2s is the stability check. The default pair is {case.tolerances.steps_rad!r} "
        "rad, so s = 5e-06 reproduces the default exactly. A step whose two torques disagree beyond "
        "the step-check tolerance fails the pose; its row then shows the failure and its reason, not "
        "a number.",
        "",
        *_table(rows),
        "",
    ]


def _range_text(case: Case) -> str:
    """The pose range of ``case`` in words, e.g. ``PIP_flex 0 to 90 deg, step 5 deg``."""
    if case.pose_range is None:
        return "no pose_range"
    vary = case.pose_range["vary"]
    if case.pose_range.get("mode") == "coordinated":  # every coordinate moves together; no step
        spans = "; ".join(f"{name} {v['start']:g} to {v['stop']:g} {v['unit']}" for name, v in vary.items())
        return f"{spans}, {case.pose_range['samples']} samples"
    return "; ".join(
        f"{name} {v['start']:g} to {v['stop']:g} {v['unit']}, step {v['step']:g} {v['unit']}"
        for name, v in vary.items()
    )


def _refinement_text(case: Case) -> str:
    """How ``sampling_sensitivity`` refines the sweep of ``case``, in words: a grid divides each
    step, a coordinated path refines its samples as ``(samples - 1) * factor + 1``."""
    factors = " and by ".join(map(str, REFINEMENT_FACTORS))
    if case.pose_range is not None and case.pose_range.get("mode") == "coordinated":
        return f"the sample spacing divided by {factors} (samples ({case.pose_range['samples']} − 1)·factor + 1)"
    return f"the step divided by {factors}"


def _judged_against(case: Case) -> str:
    """What the force verdicts are judged against: the hardware and the mount(s), as the pipeline
    labels them in a verdict."""
    mounts = ", ".join(dict.fromkeys(mount_label(c.source) for c in case.candidates))
    return f"{hardware_label(case.hardware)}, {mounts}"


def _result_labels(case: Case) -> list[str]:
    """The source label each candidate's feasibility carries: the weaker of its mount and the hardware."""
    return sorted({feasibility_source(c.source, case.hardware).value for c in case.candidates})


def _pose_label(run: RunResult, pose_id: str, coord: str) -> str:
    for p in run.poses:
        if p.pose_id == pose_id and coord in p.requested_rad:
            return f"{pose_id} ({coord} {math.degrees(p.requested_rad[coord]):.6g} deg)"
    return pose_id


def _where(run: RunResult, pose_ids: Sequence[str], coord: str, complete: bool = True) -> str:
    """The poses as text. Finding none in a run that is not ``complete`` is "unknown", not "none"."""
    found = ", ".join(_pose_label(run, i, coord) for i in pose_ids)
    if complete:
        return found or "none"
    return f"{found} (incomplete run)" if found else "unknown"


def _why_unsolved(run: RunResult, cid: str) -> str:
    """The first recorded cause of a pose with no solved force for this candidate."""
    for p in run.poses:
        if p.error is not None:
            return _failed(p.error, p.message)
        cr = next((c for c in p.candidates if c.candidate_id == cid), None)
        if cr is not None and cr.error is not None:
            return _failed(cr.error, cr.message)
        if cr is not None and cr.solution is not None and cr.solution.force_N is None and cr.solution.reason:
            return cr.solution.reason.value
    return run.logs[0] if run.logs else "no reason recorded"  # the run stopped before those poses


def _peak_and_stroke(summary) -> tuple[Q, Q]:
    peak = peak_force_N(summary)
    return (
        "unknown (no pose has a solved force)" if peak is None else peak,
        "unknown (stroke not available)" if summary.stroke_m is None else summary.stroke_m,
    )


def _fine_run(model_file: Path, case: Case, factor: int) -> RunResult:
    """The refined sweep on its own copy of the model, for another process."""
    from griplab.osim.backend import OpenSimBackend
    from griplab.osim.model import load_model

    lm = load_model(model_file, case.model.sha256, case.model.allow_hash_mismatch)
    return _run(_refined(case, factor), OpenSimBackend(lm))


def _exit_with_parent() -> None:
    """End this worker process when the report's process dies: a killed parent cannot stop it."""
    parent = multiprocessing.parent_process()

    def watch() -> None:
        if parent is not None:
            parent.join()
            os._exit(1)

    threading.Thread(target=watch, daemon=True).start()


@contextlib.contextmanager
def _refinement_pool() -> Generator[ProcessPoolExecutor, None, None]:
    """The refined sweeps' processes. An error or Ctrl-C ends them at once: waiting would hold up the
    exit, or hang it if the pool had only partly started."""
    others = set(multiprocessing.active_children())
    pool = ProcessPoolExecutor(len(REFINEMENT_FACTORS), initializer=_exit_with_parent)
    try:
        yield pool
    except BaseException:
        for process in set(multiprocessing.active_children()) - others:
            process.terminate()
        raise
    finally:
        pool.shutdown()


def _refinement_section(
    case: Case, factory, coarse: RunResult | None = None, fine: Mapping[int, RunResult] | None = None
) -> list[str]:
    coord = case.scope.target_coordinates[0]
    rows: list[Row] = []
    events: list[str] = []
    note = ""
    for factor in REFINEMENT_FACTORS:
        sens = _sampling_sensitivity(case, factory, factor, coarse=coarse, fine=(fine or {}).get(factor))
        note = sens.note
        label = f"pose sampling x{factor}"
        counts = f"{sens.n_coarse_poses} poses coarse, {sens.n_fine_poses} fine"
        for cid, d in sens.changes.items():
            before = next((x for x in sens.coarse.summaries if x.candidate_id == cid), None)
            after = next((x for x in sens.fine.summaries if x.candidate_id == cid), None)
            if before is None or after is None:
                rows.append(
                    (label, f"{cid}: peak force (N)", "unknown", "n/a",
                     "unknown (the candidate is in only one of the two runs)", counts)
                )
                continue
            for name, c, f in zip(("peak force (N)", "stroke (m)"), _peak_and_stroke(before), _peak_and_stroke(after)):
                if d["incomplete"]:  # a maximum over the solved poses only is not comparable
                    change, rel = "n/a", f"unknown ({d['incomplete_reason']})"
                    shown = f"{_fmt(f)} (solved poses only)"
                else:
                    change, rel = _change_cells(c, f)
                    shown = _fmt(f)
                rows.append((label, f"{cid}: {name}", shown, change, rel, f"coarse {_fmt(c)}; {counts}"))
            coarse_ok, fine_ok = (s.n_failed == 0 and s.n_solved >= s.n_poses for s in (before, after))
            why = "".join(
                f" {name} run not fully solved: {_cell(_why_unsolved(run, cid))}."
                for name, run, ok in (("Coarse", sens.coarse, coarse_ok), ("Fine", sens.fine, fine_ok))
                if not ok
            )
            # a pose found by the fine run is only surely new against a complete coarse run
            new_dir, new_zero = (
                _where(sens.fine, ids, coord, fine_ok and (coarse_ok or not ids))
                for ids in (d["new_direction_change_poses"], d["new_zero_leverage_poses"])
            )
            events.append(
                f"- x{factor}, `{cid}`: force direction changes at: coarse run "
                f"{_where(sens.coarse, before.direction_changes, coord, coarse_ok)}; fine run "
                f"{_where(sens.fine, after.direction_changes, coord, fine_ok)}. New direction-change poses in "
                f"the fine run (not bracketed by any coarse change interval): {new_dir}. "
                f"New zero-leverage poses: {new_zero}.{why}"
            )
    return [
        "### Pose-sampling refinement",
        "",
        f"Case `{case.case_id}`: the sweep as written ({_range_text(case)}) against the "
        f"same sweep with {_refinement_text(case)}, "
        "through `sampling_sensitivity`. Peak force is "
        "the maximum |force| over every pose of the run; stroke is the length range max(L) − min(L). "
        f"The value is the finer run's, the change is "
        f"against the coarse run. Note: {note}.",
        "",
        *_table(rows),
        "",
        *events,
        "",
    ]


Verdict = tuple[str, str, str]  # feasibility, solver direction, reasons


def _verdicts(run: RunResult, cid: str) -> dict[str, Verdict]:
    """Per pose: (feasibility, solver direction, reasons) for one candidate; failures are text."""
    out: dict[str, Verdict] = {}
    for p in run.poses:
        cr = next((c for c in p.candidates if c.candidate_id == cid), None)
        if p.error is not None:
            out[p.pose_id] = ("pose failed", "unknown", p.error.value)
        elif cr is None:
            out[p.pose_id] = ("no result", "unknown", "-")
        elif cr.error is not None:
            out[p.pose_id] = ("candidate failed", "unknown", cr.error.value)
        else:
            sol = cr.solution
            reasons = ([sol.reason] if sol is not None and sol.reason is not None else []) + list(cr.reasons)
            out[p.pose_id] = (
                cr.feasibility.value,
                "unknown" if sol is None or sol.direction is None else sol.direction,
                ", ".join(dict.fromkeys(r.value for r in reasons)) or "-",
            )
    return out


def _verdict_changes(
    base: dict[str, Verdict], other: dict[str, Verdict], label: Callable[[str], str]
) -> list[str]:
    """One text per pose whose verdict differs between the two runs (empty when none does)."""
    return [
        f"{label(pid)}: {' / '.join(base.get(pid, ('absent',)))} → {' / '.join(other.get(pid, ('absent',)))}"
        for pid in dict.fromkeys((*base, *other))
        if base.get(pid) != other.get(pid)
    ]


def _motion_verdict(run: RunResult, cid: str) -> str:
    """The candidate's whole-run feasibility (the summary's), or why there is none."""
    summary = next((s for s in run.summaries if s.candidate_id == cid), None)
    if summary is not None:
        return summary.feasibility.value
    return "unknown (" + run.post_processing.get("summaries", "no summary for this candidate") + ")"


def _verdict_counts(verdicts: dict[str, Verdict]) -> str:
    def counted(c: Counter) -> str:
        return ", ".join(f"{n} {k}" for k, n in c.items())

    feas = counted(Counter(v[0] for v in verdicts.values()))
    direction = counted(Counter(v[1] for v in verdicts.values()))
    return f"{len(verdicts)} poses: {feas}; solver direction: {direction}"


def _threshold_sections(case: Case, factory, default_run: RunResult) -> list[str]:
    coord = case.scope.target_coordinates[0]
    cids = [c.id for c in case.candidates]
    base = {cid: _verdicts(default_run, cid) for cid in cids}
    tol = case.tolerances

    def lines(field: str, values: Sequence[float], unit: str, name: str) -> list[str]:
        out = []
        for v in values:
            # an override equal to the case's own value is the same case: reuse its run
            run = (
                default_run
                if v == getattr(tol, field)
                else _run(_with_tolerances(case, **{field: v}), factory())
            )
            parts = []
            for cid in cids:
                now = _verdicts(run, cid)
                diff = _verdict_changes(base[cid], now, lambda pid: _pose_label(default_run, pid, coord))
                verdict = (
                    "no verdict changes from the default"
                    if not diff
                    else f"differs from the default at {len(diff)} pose(s): " + "; ".join(diff)
                )
                parts.append(
                    f"[{cid}] verdicts: {_verdict_counts(now)}; motion-wide verdict: "
                    f"{_motion_verdict(run, cid)}; {verdict}"
                )
            same = " (the default value)" if v == getattr(tol, field) else ""
            out.append(f"- {name} {v:g} {unit}{same}: " + " ".join(parts))
        return out

    default_parts = " ".join(
        f"[{cid}] verdicts: {_verdict_counts(base[cid])}; motion-wide verdict: "
        f"{_motion_verdict(default_run, cid)}"
        for cid in cids
    )
    verdict_def = (
        "The verdict of a pose is its candidate's feasibility, the solver's direction (push, pull, none "
        "or unknown) and the reasons behind them. The counts are per pose, not the motion-wide verdict; "
        "the motion-wide verdict is the candidate's feasibility over the whole run and is given beside them."
    )
    return [
        "### Residual tolerance",
        "",
        f"Case `{case.case_id}` ({_range_text(case)}; {len(case.poses)} poses). "
        f"{verdict_def} Default run (residual tolerance {tol.residual_Nm:g} N·m, near-zero R "
        f"{tol.near_zero_R_m_per_rad:g} m/rad): {default_parts}.",
        "",
        *lines("residual_Nm", RESIDUAL_TOLERANCES_NM, "N·m", "residual tolerance"),
        "",
        "### Near-zero R threshold",
        "",
        "Same case and verdict definition; only the near-zero R threshold changes. An actuator whose "
        "|R| at the target coordinate is below the threshold has no usable leverage there (force unknown, "
        "reason zero_leverage).",
        "",
        *lines("near_zero_R_m_per_rad", NEAR_ZERO_R_M_PER_RAD, "m/rad", "near-zero R threshold"),
        "",
    ]


# ------------------------------------------------------------------ physical-assumption section


def _physical_rows(case: Case, factory, base: _Probe) -> list[Row]:
    coord = case.scope.target_coordinates[0]
    outs = ("force", "holding")
    rows = _base_rows(base, coord, outs)

    def run_with(label: str, variant: Case) -> None:
        rows.extend(_rows(label, base, _probe(variant, factory), coord, outs))

    for end in ("A", "B"):
        for axis, name in enumerate(AXES):
            for sign in (1, -1):
                run_with(
                    f"attachment {end} {_sign(sign)}1 mm along local {name}",
                    _with_attachment(case, end, axis, sign * POSITION_STEP_M),
                )
    for k in LOAD_SCALES:
        run_with(f"load magnitude x{k:g}", _with_load(case, force_N=tuple(k * f for f in case.load.force_N)))
    for deg in LOAD_ROTATION_DEG:
        label = f"load direction rotated {_signed(deg)} deg about ground z"
        if case.load.force_frame != "ground":
            why = (
                "a rotation about ground z is defined only for force_frame 'ground'; "
                f"this case uses '{case.load.force_frame}'"
            )
            rows.extend(
                (label, _OUTPUT_NAMES[o](coord), "not applicable", "n/a", "n/a", why) for o in outs
            )
        else:
            run_with(label, _with_load(case, force_N=_rotated_about_z(case.load.force_N, deg)))
    for axis, name in enumerate(AXES):
        for sign in (1, -1):
            run_with(
                f"contact point {_sign(sign)}1 mm along local {name}",
                _with_load(case, point_local_m=_shift(case.load.point_local_m, axis, sign * POSITION_STEP_M)),
            )
    return rows


def _physical_section(case: Case, factory, base: _Probe) -> list[str]:
    coord = case.scope.target_coordinates[0]
    pose = case.poses[0]
    load, cand = case.load, case.candidates[0]
    human = case.scope.human_contribution_Nm.get(coord)
    pose_text = ", ".join(f"{k} {v:g}" for k, v in pose.source_values.items())
    point = lambda a: f"{a.body} at local {tuple(round(x, 9) for x in a.point_local_m)} m"
    return [
        f"Case `{case.case_id}`, pose `{pose.id}` ({pose_text}; {pose.source_unit}). Load on `{load.body}` at "
        f"local {tuple(round(x, 9) for x in load.point_local_m)} m, force {load.force_N} N in frame "
        f"'{load.force_frame}' (source: {load.source}). Candidate `{cand.id}` (source {cand.source.value}): "
        f"A on {point(cand.a)}, B on {point(cand.b)}. Each row changes one assumption of this case and "
        "re-runs the whole pipeline.",
        "",
        "Outputs: the force the actuator must supply on the target coordinate (positive is push, negative is "
        "pull), and the "
        f"holding torque of {coord}. The assist torque is assist fraction x (holding torque - human "
        f"contribution) = {case.scope.assist_fraction:g} x (holding - {human!r} N·m) = "
        f"{_fmt(base.assist_Nm)} N·m at the default. The holding torque depends on the load and the pose "
        "only, so an attachment change leaves it unchanged. The verdict in each force note is judged "
        f"against: {_judged_against(case)}.",
        "",
        *_table(_physical_rows(case, factory, base)),
        "",
    ]


# ------------------------------------------------------------------ the report


def _git_state() -> str:
    """The HEAD commit of the repo, and whether the working tree has uncommitted changes."""
    from griplab.osim.environment import environment_identity  # pure: it never imports opensim

    ident = environment_identity(with_opensim=False)
    commit, dirty = ident["git_commit"], ident["git_dirty"]
    if commit is None:
        return "unavailable (git could not be run here)"
    if dirty is None:
        return f"{commit} (working-tree state unknown)"
    return f"{commit} ({'uncommitted changes in the working tree' if dirty else 'working tree clean'})"


def _header(
    backend: str, backend_source: Source, single: Case, sweep: Case, model_lines: list[str], files: tuple
) -> list[str]:
    hw = single.hardware
    labels = _result_labels(single)
    not_computed = "" if Source.COMPUTED.value in labels else ", not `computed`"
    mounts = ", ".join(sorted({c.source.value for c in single.candidates}))
    hardware = "no hardware profile" if hw is None else f"{hw.id} ({hw.source})"
    what = (
        "OpenSim kinematics on the Wrist_Model"
        if backend == "opensim"
        else "planar three-link finger fixture, PlanarFinger; no OpenSim model"
    )
    basis = (
        "only the kinematics (holding torque, R) come from the OpenSim model,"
        if backend == "opensim"
        else "every number comes from the analytic fixture, not from a model,"
    )
    return [
        "# Sensitivity report",
        "",
        f"- Date (UTC): {datetime.now(timezone.utc).date().isoformat()}",
        f"- Backend: {backend} ({what})",
        *model_lines,
        f"- Git commit: {_git_state()}",
        f"- Cases: one pose {files[0]} (`{single.case_id}`, candidate `{single.candidates[0].id}`); sweep "
        f"{files[1]} (`{sweep.case_id}`, {len(sweep.poses)} poses)",
        f"- Source labels: backend result `{backend_source.value}`; attachment points `{mounts}` "
        f"(placeholders, not real mounting data); hardware profile {hardware} (invented ratings); "
        f"load `{single.load.source}`. The forces and verdicts below are therefore labelled "
        f"`{', '.join(labels)}`{not_computed}: {basis} and every attachment point and rating is a "
        "placeholder.",
        "- Scope: this is a numerical and assumption sensitivity of a static model, not a physical "
        "validation. It is not a safety, motor-selection or powered-testing result; physical_validation "
        "stays unassessed.",
        "",
    ]


def run_report(backend: str, out: Path, model: Path | None = None) -> None:
    """Run the sensitivity runs and write the report to ``out`` (markdown, UTF-8).

    ``backend`` is "opensim" (the real model: ``cases/first_case_pip_synthetic.json`` and
    ``cases/first_case_pip_sweep.json``; ``model`` is resolved like the CLI does, flag then the case
    then GRIPLAB_MODEL, and hash-checked against the case's pinned hash) or "analytic" (the analytic
    fixture case, and the same case with a PIP_flex 0-90 deg sweep; no model). Raises GripLabError
    (INVALID_INPUT for an unknown backend or an unsafe ``out``, the CLI's model errors otherwise)
    before anything is written. The refined sweeps of the real model run in processes of their own, so
    a script that calls this needs the ``if __name__ == "__main__"`` guard.
    """
    if backend not in BACKENDS:
        raise GripLabError(Reason.INVALID_INPUT, f"backend must be one of {BACKENDS}, got {backend!r}", "backend")
    out = Path(out).resolve()
    model_file: Path | None = None
    if backend == "analytic":
        from griplab.core.analytic import PlanarFinger

        single, sweep = parse_case(_analytic_raw()), parse_case(_analytic_sweep_raw())
        files = (
            f"`{ANALYTIC_CASE}`",
            f"`{ANALYTIC_CASE}` plus a PIP_flex 0-90 deg `pose_range` built in code",
        )
        refuse_protected_output(out, None, "out")
        factory: Callable[[], KinematicsBackend] = PlanarFinger
        backend_source = PlanarFinger.source
        model_lines = ["- Model: none (the analytic backend uses no model)"]
    else:
        from griplab.cli import resolve_model_path
        from griplab.osim.backend import OpenSimBackend
        from griplab.osim.model import load_model

        single, sweep = load_case(REPO_ROOT / SINGLE_CASE), load_case(REPO_ROOT / SWEEP_CASE)
        files = (f"`{SINGLE_CASE}`", f"`{SWEEP_CASE}`")
        model_file = resolve_model_path(single, None if model is None else str(model))
        refuse_protected_output(out, model_file, "out")
        lm = load_model(model_file, single.model.sha256, single.model.allow_hash_mismatch)
        factory = lambda: OpenSimBackend(lm)  # a fresh backend for every run
        backend_source = OpenSimBackend.source
        model_lines = [
            f"- Model file: `{lm.path.name}`",
            f"- Model SHA-256: `{lm.sha256}` (hash check against the case's pinned hash: {lm.hash_status})",
            f"- OpenSim version: {lm.opensim_version}",
        ]
    base = _probe(single, factory)  # the one default run of the single-pose case
    header = _header(backend, backend_source, single, sweep, model_lines, files)
    with _refinement_pool() if model_file else contextlib.nullcontext() as pool:
        futures = {f: pool.submit(_fine_run, model_file, sweep, f) for f in REFINEMENT_FACTORS} if pool else {}
        # fresh runs: its 5e-06 row checks that the default pair is reproduced
        derivative = _derivative_step_section(single, factory, base)
        factory = _replaying(factory)
        default_sweep = _run(sweep, factory())  # shared by the two sections that need it
        thresholds = _threshold_sections(sweep, factory, default_run=default_sweep)
        physical = _physical_section(single, factory, base)
        fine = {f: future.result() for f, future in futures.items()}
    text = "\n".join(
        [
            *header,
            "## Numerical sensitivity",
            "",
            "Numerical settings change while every physical input stays at the case value. A change here "
            "means the answer depends on a numerical choice, not on the hand or the actuator.",
            "",
            *derivative,
            *_refinement_section(sweep, factory, coarse=default_sweep, fine=fine),
            *thresholds,
            "## Physical-assumption sensitivity",
            "",
            *physical,
        ]
    )
    try:
        out.parent.mkdir(parents=True, exist_ok=True)
        partial = out.with_name(f".{out.name}.tmp")  # so an interrupted write never damages ``out``
        try:
            partial.write_text(text, encoding="utf-8")
            os.replace(partial, out)
        finally:
            partial.unlink(missing_ok=True)
    except OSError as exc:
        raise GripLabError(Reason.INVALID_INPUT, f"cannot write {out}: {exc}", "out") from None
