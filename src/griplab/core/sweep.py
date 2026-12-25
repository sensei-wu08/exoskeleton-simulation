"""Pose sets, sweep aggregation and plot-ready series (G8.1-G8.4, G8.8). No opensim.

``expand_pose_range`` turns a case's ``pose_range`` into poses (appended after the explicit
ones at parse time). ``summarise_candidate`` reduces one candidate's per-pose results to the
numbers a reader needs (largest push and pull, length range, stroke, worst residual, where the
force changes direction, speed when the poses are a timed path) and a feasibility that never
rests on the successful poses alone. ``coupled_motion_checks`` gives each actuator of a coupled
sweep the same stroke and speed checks. ``series_rows`` is the plot-ready table behind ``series.csv``.

Everything here is a set of *discrete samples*. Nothing between two poses is evaluated, so no
result is a continuous-motion guarantee (``SAMPLING_NOTE``).

``pose_range`` (strict; unknown keys, a bad mode or a missing field give GripLabError with the
dotted field path)::

    {"base": "<explicit pose id>", "mode": "independent_grid",
     "vary": {"PIP_flex": {"start": 0, "stop": 90, "step": 5, "unit": "deg"}}}

    {"base": "<explicit pose id>", "mode": "coordinated", "samples": 5, "duration_s": 2,
     "vary": {"PIP_flex": {"start": 0, "stop": 90, "unit": "deg"}}}

* ``independent_grid``: the Cartesian product of every varied coordinate's grid, ids
  ``grid-0001``... The first ``vary`` key is the slowest. Each grid is ``start + i*step`` for
  ``i = 0..n`` with ``n = floor((stop-start)/step + 1e-9)``; the last value snaps to ``stop``
  when within ``1e-9*max(1, |stop|)``, so an on-step ``stop`` is included and an off-step one
  is not. ``step`` is finite and > 0, ``start <= stop``.
* ``coordinated``: every varied coordinate steps together along ``numpy.linspace(start, stop,
  samples)`` (any direction), ids ``path-0001``... ``samples`` is an int >= 2 (a path of one
  sample is not a path), and a ``step`` key is refused rather than ignored. ``duration_s`` is
  optional and > 0 (zero is refused, never read as untimed): with it
  ``time_s = linspace(0, duration_s, samples)``, without it the path is untimed.
* A varied coordinate must be one the base pose lists (an omitted coordinate is never
  defaulted to 0). The base must be an explicit pose. At most ``MAX_EXPANDED_POSES`` poses.
* The expanded poses keep the base pose's unit in ``source_values``; ``values_rad`` come from
  the vary entry's own unit.
"""

from __future__ import annotations

import dataclasses
import itertools
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass

import numpy as np

# The parser helpers are shared with case.py on purpose: one strictness and one error style.
from griplab.core.case import Case, Hardware, NamedPose
from griplab.core.feasibility import check_speed, check_stroke, without_hardware
from griplab.core.parsing import as_float, check_unit, convert, fail, num, obj
from griplab.core.states import STATUS_APPROXIMATE, Check, Feasibility, Outcome, Reason, Source
from griplab.core.units import to_rad
from griplab.results import CandidateResult, RunResult

SAMPLING_NOTE = "discrete samples only; no continuous-motion guarantee"
MAX_EXPANDED_POSES = 10_000
MODES = ("independent_grid", "coordinated")
_ID_PREFIX = {"independent_grid": "grid", "coordinated": "path"}
_GRID_EPS = 1e-9
_EXPLICIT = "explicit"


# ------------------------------------------------------------------ expansion


def _grid_values(entry: dict, path: str) -> list[float]:
    start = num(entry["start"], f"{path}.start")
    stop = num(entry["stop"], f"{path}.stop")
    step = num(entry["step"], f"{path}.step")
    if not step > 0:
        raise fail(Reason.INVALID_INPUT, f"step must be > 0, got {step!r}", f"{path}.step")
    if start > stop:
        raise fail(Reason.INVALID_INPUT, f"start {start!r} exceeds stop {stop!r}", f"{path}.start")
    span = (stop - start) / step
    n = math.floor(span + _GRID_EPS) if math.isfinite(span) else None
    # The cap counts the values (floor first): a fractional remainder adds none.
    if n is None or n + 1 > MAX_EXPANDED_POSES:
        raise fail(
            Reason.INVALID_INPUT,
            f"this grid has more than {MAX_EXPANDED_POSES} values; use a larger step",
            f"{path}.step",
        )
    values = [start + i * step for i in range(n + 1)]
    if abs(values[-1] - stop) <= _GRID_EPS * max(1.0, abs(stop)):
        values[-1] = stop
    return values


def _path_values(entry: dict, samples: int, path: str) -> list[float]:
    start = num(entry["start"], f"{path}.start")
    stop = num(entry["stop"], f"{path}.stop")
    return [float(v) for v in np.linspace(start, stop, samples)]


def _source_value(value: float, unit: str, rad: float, base_unit: str) -> float:
    """``value`` (given in ``unit``) as the number to show in the base pose's unit."""
    if unit == base_unit:
        return value  # exactly as written: 45 deg stays 45.0, never 45.00000000000001
    return math.degrees(rad) if base_unit == "deg" else rad


def expand_pose_range(base: NamedPose, pose_range: dict) -> tuple[NamedPose, ...]:
    """Expand ``pose_range`` (see the module docstring) into poses derived from ``base``.

    Raises GripLabError(INVALID_INPUT / MISSING_FIELD / NON_FINITE / UNIT_UNKNOWN) with the
    dotted field path (``pose_range.vary.PIP_flex.step``). Pure: nothing is modified.
    """
    top = obj(pose_range, "pose_range", ("base", "mode", "vary"), ("samples", "duration_s"))
    mode = top["mode"]
    if mode not in MODES:
        raise fail(Reason.INVALID_INPUT, f"mode must be one of {MODES}, got {mode!r}", "pose_range.mode")
    if top["base"] != base.id:
        raise fail(
            Reason.INVALID_INPUT,
            f"base {top['base']!r} is not the pose this range is expanded from ({base.id!r})",
            "pose_range.base",
        )
    coordinated = mode == "coordinated"
    for key in ("samples", "duration_s"):
        if key in top and not coordinated:
            raise fail(
                Reason.INVALID_INPUT, f"{key} is only used by the coordinated mode", f"pose_range.{key}"
            )
    samples, duration = 0, None
    if coordinated:
        if "samples" not in top:
            raise fail(Reason.MISSING_FIELD, "missing required key 'samples'", "pose_range.samples")
        samples = top["samples"]
        if isinstance(samples, bool) or not isinstance(samples, int):
            raise fail(Reason.INVALID_INPUT, f"samples must be an integer, got {samples!r}", "pose_range.samples")
        if not 2 <= samples <= MAX_EXPANDED_POSES:
            raise fail(
                Reason.INVALID_INPUT,
                f"samples must be between 2 and {MAX_EXPANDED_POSES}, got {samples}",
                "pose_range.samples",
            )
        duration = num(top.get("duration_s"), "pose_range.duration_s", allow_null=True)
        # A zero duration would put every sample at time 0: no speed can be computed from it, and
        # it must not silently read as "untimed". Leave the key out (or null) for an untimed path.
        if duration is not None and not duration > 0:
            raise fail(
                Reason.INVALID_INPUT,
                f"duration must be > 0, got {duration!r}; omit duration_s for an untimed path",
                "pose_range.duration_s",
            )

    vary = top["vary"]
    if not isinstance(vary, dict):
        raise fail(Reason.INVALID_INPUT, "expected an object", "pose_range.vary")
    if not vary:
        raise fail(Reason.INVALID_INPUT, "vary needs at least one coordinate", "pose_range.vary")
    names, grids, units, rads = [], [], [], []
    required = ("start", "stop", "unit") if coordinated else ("start", "stop", "step", "unit")
    for name, entry in vary.items():
        path = f"pose_range.vary.{name}"
        if name not in base.values_rad:
            raise fail(
                Reason.INVALID_INPUT,
                f"{name!r} is not a coordinate of the base pose {base.id!r}; "
                "an omitted coordinate is never defaulted",
                path,
            )
        entry = obj(entry, path, required)
        unit = entry["unit"]
        check_unit(to_rad, unit, f"{path}.unit")
        values = _path_values(entry, samples, path) if coordinated else _grid_values(entry, path)
        names.append(name)
        grids.append(values)
        units.append(unit)
        rads.append([convert(to_rad, v, unit, path) for v in values])

    if coordinated:
        index_sets = [(i,) * len(names) for i in range(samples)]
        times = (
            [as_float(t) for t in np.linspace(0.0, duration, samples)] if duration is not None else None
        )
    else:
        total = math.prod(len(g) for g in grids)
        if total > MAX_EXPANDED_POSES:
            raise fail(
                Reason.INVALID_INPUT,
                f"the grid has {total} poses; the limit is {MAX_EXPANDED_POSES}",
                "pose_range.vary",
            )
        index_sets = list(itertools.product(*(range(len(g)) for g in grids)))
        times = None

    prefix = _ID_PREFIX[mode]
    poses = []
    for k, idx in enumerate(index_sets):
        rad = dict(base.values_rad)
        src = dict(base.source_values)
        for name, grid, unit, rgrid, i in zip(names, grids, units, rads, idx, strict=True):
            rad[name] = rgrid[i]
            src[name] = _source_value(grid[i], unit, rgrid[i], base.source_unit)
        poses.append(
            NamedPose(
                id=f"{prefix}-{k + 1:04d}",
                values_rad=rad,
                source_values=src,
                source_unit=base.source_unit,
                time_s=None if times is None else times[k],
            )
        )
    return tuple(poses)


def explicit_pose_ids(case: Case) -> frozenset[str]:
    """Ids of the poses the case file lists itself (the expanded ones are not in ``raw``)."""
    raw = case.raw.get("poses") if isinstance(case.raw, dict) else None
    if not isinstance(raw, list):
        return frozenset()
    return frozenset(p["id"] for p in raw if isinstance(p, dict) and "id" in p)


def pose_set_record(case: Case) -> dict:
    """What was evaluated and how the pose set was interpreted (saved in the report)."""
    explicit = explicit_pose_ids(case)
    mode = case.pose_range["mode"] if case.pose_range else _EXPLICIT
    return {
        "interpretation": mode,
        "pose_range": case.pose_range,
        "evaluated_poses": [
            {
                "id": p.id,
                "origin": "explicit" if p.id in explicit else "expanded",
                "unit": p.source_unit,
                "source_values": dict(p.source_values),
                "time_s": p.time_s,
            }
            for p in case.poses
        ],
    }


# ------------------------------------------------------------------ summaries


@dataclass(frozen=True)
class CandidateSummary:
    """One candidate over a set of poses.

    Aggregates cover the *solved* poses only; a pose that errored or has no force is listed in
    ``warnings`` and makes ``feasibility`` at best ``unassessed``. A ``None`` maximum means no
    solved pose pushes (or pulls); ``stroke_m`` is ``None`` with fewer than two known lengths
    (the stroke check says why). ``source`` is the weakest per-pose source label. ``reasons``
    is why an INFEASIBLE candidate is infeasible (the failing summary checks and the reasons of
    its infeasible poses, de-duplicated, first seen first); empty for any other feasibility.
    ``n_solved`` counts the poses with a solved force, so a candidate whose every force is a real
    0 (both maxima ``None``) can be told from one with no solved force at all.

    ``n_failed`` counts the poses that have *no result for this candidate*: a pose that failed
    (and so failed for every candidate) and a candidate-level error at a pose that ran. It is not
    the run's count of failed poses (``RunResult.n_failed_poses``), so it can exceed it.

    ``direction_changes`` lists the poses where the force direction differs from the previous
    *solved* pose **in run order** (the order the poses were run: the case's explicit poses first,
    then the expanded ones). That order is not always the physical order of a motion, so the jump
    from an explicit pose to the first expanded pose can count as a change even though nothing
    flipped within the swept range. On a grid of several coordinates (the first varies slowest) the
    run order also wraps around: when an inner coordinate restarts, the previous pose is far away
    in pose space, so a change there can be a wrap-around rather than a flip. Unsolved and
    zero-force poses are skipped.

    ``checks`` are the whole-motion checks: stroke, the worst per-pose force limit and speed
    (``not_applicable`` unless the poses are a timed coordinated path).
    """

    candidate_id: str
    n_poses: int
    n_failed: int
    max_push_N: float | None
    max_pull_N: float | None  # a positive magnitude
    min_length_m: float | None
    max_length_m: float | None
    stroke_m: float | None
    worst_residual_Nm: float | None  # signed, at the pose of the largest magnitude
    worst_residual_pose: str | None
    direction_changes: tuple[str, ...]
    max_length_rate_m_per_s: float | None
    speed_reason: Reason | None
    checks: tuple[Check, ...]
    warnings: tuple[tuple[Reason, str], ...]
    feasibility: Feasibility
    sampling_note: str
    source: Source | None = None
    reasons: tuple[Reason, ...] = ()
    n_solved: int = 0


_SOURCE_STRENGTH = {Source.SYNTHETIC_FIXTURE: 0, Source.COMPUTED: 1, Source.REFERENCE: 2}


def weakest_source(sources) -> Source | None:
    """The weakest label (synthetic_fixture < computed < reference); None when there are none."""
    found = [s for s in sources if s is not None]
    return min(found, key=_SOURCE_STRENGTH.__getitem__) if found else None


def _length(r: CandidateResult) -> float | None:
    return r.geometry.length_m if r.error is None and r.geometry is not None else None


def _force(r: CandidateResult) -> float | None:
    return r.solution.force_N if r.error is None and r.solution is not None else None


def _unsolved_reason(r: CandidateResult) -> Reason:
    if r.error is not None:
        return r.error
    if r.solution is not None and r.solution.reason is not None:
        return r.solution.reason
    # No error and no solution reason: the result record lacks the solution (or geometry) it should
    # carry. The pipeline never builds one, so only a griplab bug reaches this; series_rows runs
    # outside the post-processing guard, so it is a labelled null, never an exception.
    return Reason.INTERNAL_INCONSISTENCY


def solved_direction(r: CandidateResult) -> str | None:
    """``"push"`` or ``"pull"`` for a result with a solved, non-zero force; ``None`` for an
    unsolved result or a zero demand (direction ``"none"``). The one rule for which poses count
    towards a direction change, shared with ``compare.compare_runs``."""
    sol = r.solution if r.error is None else None
    if sol is None or sol.force_N is None or sol.direction not in ("push", "pull"):
        return None
    return sol.direction


def _direction_changes(results: Sequence[CandidateResult]) -> tuple[str, ...]:
    changes: list[str] = []
    previous: str | None = None
    for r in results:
        direction = solved_direction(r)
        if direction is None:
            continue  # unsolved, or zero demand ("none"): never a spurious change
        if previous is not None and direction != previous:
            changes.append(r.pose_id)
        previous = direction
    return tuple(changes)


def _speed(
    results: Sequence[CandidateResult], pose_times: Mapping[str, float | None], mode: str
) -> tuple[float | None, Reason | None]:
    """Largest |dL/dt| along a timed coordinated path; None with the reason otherwise.

    Only poses named in ``pose_times`` are on the path (the pipeline leaves the explicit poses
    out of a coordinated path). Pairs with dt <= 0 are skipped. Never inf or NaN.
    """
    if len(results) < 2:
        return None, Reason.SINGLE_POSE
    if mode != "coordinated":
        return None, Reason.NOT_TIMED
    path = [r for r in results if r.pose_id in pose_times]
    if len(path) < 2 or any(pose_times[r.pose_id] is None for r in path):
        return None, Reason.NOT_TIMED
    unknown = [r for r in path if _length(r) is None]
    if unknown:  # a missing length could hide the fastest step, so no maximum is claimed
        return None, _unsolved_reason(unknown[0])
    rates = []
    for a, b in itertools.pairwise(path):
        dt = pose_times[b.pose_id] - pose_times[a.pose_id]
        if dt > 0:
            rates.append(abs(_length(b) - _length(a)) / dt)
    if not rates:
        return None, Reason.NOT_TIMED
    return max(rates), None


def _utilisation(check: Check) -> float:
    if check.value is None or check.threshold is None or check.threshold <= 0:
        return 0.0
    return abs(check.value) / check.threshold


_OUTCOME_RANK = {Outcome.FAIL: 3, Outcome.UNASSESSED: 2, Outcome.PASS: 1, Outcome.NOT_APPLICABLE: 0}


def _worst_force_check(results: Sequence[CandidateResult]) -> Check:
    """The per-pose force-limit check with the worst outcome (FAIL, UNASSESSED, then the highest
    use of the rating). A pose with no force-limit check cannot be passed over: a worst that
    passed is then downgraded to UNASSESSED, so the check never rests on the successful poses."""
    named = [(r, c) for r in results for c in r.checks if c.name == "force_limit"]
    unchecked = [r for r in results if not any(c.name == "force_limit" for c in r.checks)]
    name, unit = "force_limit", "N"
    if not named:
        reason = _unsolved_reason(unchecked[0]) if unchecked else Reason.MISSING_FIELD
        # No results at all: the poses are what is missing. (A parsed case has at least one pose,
        # so only a direct call with an empty list gets here.)
        why = "no poses" if not unchecked else "no pose has a force-limit check"
        return Check(name, Outcome.UNASSESSED, None, None, unit, reason, why)
    r, worst = max(named, key=lambda rc: (_OUTCOME_RANK[rc[1].outcome], _utilisation(rc[1])))
    at = f"worst at pose {r.pose_id}" + (f": {worst.message}" if worst.message else "")
    if unchecked and worst.outcome in (Outcome.PASS, Outcome.NOT_APPLICABLE):
        ids = ", ".join(u.pose_id for u in unchecked)
        return Check(
            name, Outcome.UNASSESSED, worst.value, worst.threshold, unit, _unsolved_reason(unchecked[0]),
            f"force limit not assessed at pose {ids}; {at}",
        )
    return dataclasses.replace(worst, message=at)


def _stroke_check(results: Sequence[CandidateResult], hw: Hardware | None) -> Check:
    lengths = [_length(r) for r in results]
    unknown = next((r for r in results if _length(r) is None), None)
    reason = _unsolved_reason(unknown) if unknown is not None else None  # no unknown length: no reason needed
    return without_hardware(check_stroke(lengths, hw, unknown_reason=reason), hw)


def _summary_feasibility(results: Sequence[CandidateResult], checks: Sequence[Check]) -> Feasibility:
    """Any INFEASIBLE pose or failing summary check, else any error / UNASSESSED, else FEASIBLE."""
    if any(r.feasibility is Feasibility.INFEASIBLE for r in results) or any(
        c.outcome is Outcome.FAIL for c in checks
    ):
        return Feasibility.INFEASIBLE
    if (
        not results
        or any(r.error is not None or r.feasibility is Feasibility.UNASSESSED for r in results)
        or any(c.outcome is Outcome.UNASSESSED for c in checks)
    ):
        return Feasibility.UNASSESSED
    if all(r.feasibility is Feasibility.NOT_APPLICABLE for r in results):
        return Feasibility.NOT_APPLICABLE
    return Feasibility.FEASIBLE


def _infeasible_reasons(results: Sequence[CandidateResult], checks: Sequence[Check]) -> tuple[Reason, ...]:
    """Why a candidate is infeasible: failing summary checks, then each infeasible pose's own
    reasons (falling back to that pose's failing checks). De-duplicated, first seen first."""
    seen: dict[Reason, None] = {}
    for c in checks:
        if c.outcome is Outcome.FAIL and c.reason is not None:
            seen.setdefault(c.reason)
    for r in results:
        if r.feasibility is not Feasibility.INFEASIBLE:
            continue
        own = r.reasons or tuple(c.reason for c in r.checks if c.outcome is Outcome.FAIL and c.reason is not None)
        for reason in own:
            seen.setdefault(reason)
    return tuple(seen)


def summarise_candidate(
    candidate_id: str,
    results: Sequence[CandidateResult],
    pose_times: Mapping[str, float | None],
    mode: str,
    hw: Hardware | None,
) -> CandidateSummary:
    """Reduce one candidate's per-pose ``results`` (in run order) to a ``CandidateSummary``.

    ``pose_times`` maps pose id to ``time_s`` for the poses that count towards speed. Speed is
    computed only when ``mode == "coordinated"`` and every pose named in ``pose_times`` has a
    time; one pose gives ``None``/SINGLE_POSE, anything else untimed ``None``/NOT_TIMED.
    """
    results = list(results)
    forces = [(r, f) for r in results if (f := _force(r)) is not None]
    pushes = [f for _, f in forces if f > 0]
    pulls = [-f for _, f in forces if f < 0]
    lengths = [L for r in results if (L := _length(r)) is not None]
    residuals = [
        (r, r.solution.residual_Nm)
        for r in results
        if r.error is None and r.solution is not None and r.solution.residual_Nm is not None
    ]
    worst_r = max(residuals, key=lambda rv: abs(rv[1])) if residuals else None

    changes = _direction_changes(results)
    warnings: list[tuple[Reason, str]] = []
    unsolved: dict[Reason, list[str]] = {}
    for r in results:
        if _force(r) is None:
            unsolved.setdefault(_unsolved_reason(r), []).append(r.pose_id)
    for reason, pose_ids in unsolved.items():
        warnings.append((reason, f"{', '.join(pose_ids)}: no solved force; the aggregates exclude these poses"))
    if changes:
        warnings.append(
            (
                Reason.FORCE_DIRECTION_CHANGE,
                f"{', '.join(changes)}: force direction differs from the previous solved pose in "
                "run order (explicit poses first, then the expanded ones; on a multi-coordinate grid "
                "run order can also change at a product wrap-around, not only at the jump from the "
                "explicit poses to the grid)",
            )
        )

    rate, speed_reason = _speed(results, pose_times, mode)
    checks = (
        _stroke_check(results, hw),
        _worst_force_check(results),
        # speed_reason is None only with a rate
        without_hardware(check_speed(rate, hw, speed_reason=speed_reason), hw),
    )
    feasibility = _summary_feasibility(results, checks)
    return CandidateSummary(
        candidate_id=candidate_id,
        n_poses=len(results),
        n_failed=sum(1 for r in results if r.error is not None),
        max_push_N=max(pushes) if pushes else None,
        max_pull_N=max(pulls) if pulls else None,
        min_length_m=min(lengths) if lengths else None,
        max_length_m=max(lengths) if lengths else None,
        stroke_m=max(lengths) - min(lengths) if len(lengths) >= 2 else None,
        worst_residual_Nm=None if worst_r is None else as_float(worst_r[1]),
        worst_residual_pose=None if worst_r is None else worst_r[0].pose_id,
        direction_changes=changes,
        max_length_rate_m_per_s=rate,
        speed_reason=speed_reason,
        checks=checks,
        warnings=tuple(warnings),
        feasibility=feasibility,
        sampling_note=SAMPLING_NOTE,
        source=weakest_source(r.source for r in results),
        reasons=_infeasible_reasons(results, checks) if feasibility is Feasibility.INFEASIBLE else (),
        n_solved=len(forces),
    )


# ------------------------------------------------------------------ from a run


def _placeholder(
    candidate, run_source: Source, pose_id: str, reason: Reason, message: str
) -> CandidateResult:
    """The candidate's result at a pose that has none (the pose failed or was not run). Its
    source is the weaker of the declared mount and the run's source: no result claims more than
    the backend had."""
    return CandidateResult(
        candidate.id, pose_id, error=reason, message=message,
        source=weakest_source((candidate.source, run_source)),
    )


def _slots(run: RunResult):
    """``(pose_id, PoseResult | None)`` for every pose of the case, in order. ``None`` is a pose
    the run never reached (cancelled or aborted)."""
    done = {p.pose_id: p for p in run.poses}
    return [(p.id, done.get(p.id)) for p in run.case.poses]


def candidate_results(run: RunResult, candidate) -> list[CandidateResult]:
    """One result per case pose for ``candidate``: a failed or unreached pose gets an errored
    placeholder carrying the pose's reason (CANCELLED if the pose was never run)."""
    out = []
    for pose_id, pose in _slots(run):
        if pose is None:
            out.append(_placeholder(candidate, run.source, pose_id, Reason.CANCELLED, "pose not run"))
        elif pose.error is not None:
            out.append(_placeholder(candidate, run.source, pose_id, pose.error, pose.message or ""))
        else:
            found = next((c for c in pose.candidates if c.candidate_id == candidate.id), None)
            # A pose that ran evaluates every candidate, so a missing result is a griplab bug; the
            # row is then a labelled null (series_rows is outside the post-processing guard).
            out.append(
                found
                or _placeholder(
                    candidate, run.source, pose_id, Reason.INTERNAL_INCONSISTENCY, "no result"
                )
            )
    return out


def _pose_times(case: Case) -> tuple[str, dict[str, float | None]]:
    """The pose-set mode and the ``pose id -> time_s`` map of the poses that count towards speed.
    On a coordinated path the explicit poses are left out: they are not on the path."""
    mode = case.pose_range["mode"] if case.pose_range else _EXPLICIT
    explicit = explicit_pose_ids(case)
    times = {
        p.id: p.time_s for p in case.poses if mode != "coordinated" or p.id not in explicit
    }
    return mode, times


def summarise_run(run: RunResult) -> list[CandidateSummary]:
    """One ``CandidateSummary`` per candidate over all of the case's poses."""
    case = run.case
    mode, times = _pose_times(case)
    return [
        summarise_candidate(c.id, candidate_results(run, c), times, mode, case.hardware)
        for c in case.candidates
    ]


def coupled_motion_checks(run: RunResult) -> tuple[Check, ...]:
    """Each actuator's whole-motion checks for a coupled sweep: for every candidate in case order,
    its stroke check then its speed check, named ``stroke:<id>`` and ``speed:<id>``.

    They are built by the single-joint rules, over every pose of the case (``candidate_results``:
    a failed or unreached pose is a placeholder carrying its reason, so an unknown length is never
    dropped and the stroke check is then UNASSESSED). Speed uses only the poses of a timed
    coordinated path; anything else is NOT_APPLICABLE. A case with fewer than two poses has no
    motion to check and gives ``()``.
    """
    case = run.case
    if len(case.poses) < 2:
        return ()
    mode, times = _pose_times(case)
    hw = case.hardware
    checks: list[Check] = []
    for candidate in case.candidates:
        results = candidate_results(run, candidate)
        rate, speed_reason = _speed(results, times, mode)
        for check in (
            _stroke_check(results, hw),
            without_hardware(check_speed(rate, hw, speed_reason=speed_reason), hw),
        ):
            checks.append(dataclasses.replace(check, name=f"{check.name}:{candidate.id}"))
    return tuple(checks)


# The fixed columns. The requested-coordinate columns (``coordinate_columns``) go after time_s.
SERIES_COLUMNS = (
    "candidate_id", "pose_id", "pose_index", "time_s", "force_N", "length_m", "residual_Nm",
    "status", "source",
)
STATUS_OK = "ok"


def coordinate_columns(case: Case) -> list[tuple[str, str, str]]:
    """``(coordinate, column name, unit)`` for each coordinate the pose range varies, in ``vary``
    order. The column is ``<coordinate>_<unit>`` (``PIP_flex_deg``) and the unit is the base
    pose's own, the one the expanded poses are written in. No pose range gives no columns."""
    if not case.pose_range:
        return []
    base = next((p for p in case.poses if p.id == case.pose_range["base"]), None)
    if base is None:  # cannot happen for a parsed case; never guess a unit
        return []
    return [(name, f"{name}_{base.source_unit}", base.source_unit) for name in case.pose_range["vary"]]


def _requested_cell(pose: NamedPose, coord: str, unit: str) -> float | None:
    """The pose's requested value of ``coord`` in ``unit``; ``None`` if the pose lacks it (never
    defaulted). A pose already in ``unit`` shows its value exactly as written."""
    if coord not in pose.values_rad:
        return None
    if pose.source_unit == unit and coord in pose.source_values:
        return pose.source_values[coord]
    return math.degrees(pose.values_rad[coord]) if unit == "deg" else pose.values_rad[coord]


def series_rows(run: RunResult) -> list[dict]:
    """The plot-ready table: one row per candidate and pose, in run order.

    Columns are ``candidate_id``, ``pose_id``, ``pose_index``, ``time_s``, one
    ``<coordinate>_<unit>`` column per coordinate the pose range varies (the *requested* value
    in the base pose's unit, filled on every row including failed poses), then ``force_N``,
    ``length_m``, ``residual_Nm``, ``status``, ``source``. An unknown number is ``""`` (an empty
    CSV cell), never 0, and its row's ``status`` names the reason (the error of a failed pose or
    candidate, else the solver's reason, e.g. ``load_unknown``). An explicit pose that lacks a
    varied coordinate gets an empty cell for it, and its status is ``missing_field`` unless the
    row already has a reason. ``status`` is ``ok`` only when the force, the length, the residual
    and the coordinate values are all known. It says whether the numbers exist, not whether the
    candidate is feasible there: a force over the rating is still ``ok``. ``source`` is that
    candidate result's own source label. ``pose_index`` is the pose's place in the case.
    """
    case = run.case
    if case.scope.solver == "coupled":
        return _coupled_series_rows(run)
    times = {p.id: p.time_s for p in case.poses}
    poses = {p.id: p for p in case.poses}
    columns = coordinate_columns(case)
    rows: list[dict] = []
    for cand in case.candidates:
        for index, cr in enumerate(candidate_results(run, cand)):
            sol = cr.solution if cr.error is None else None
            force = None if sol is None else sol.force_N
            residual = None if sol is None else sol.residual_Nm
            length = _length(cr)
            coords = {col: _requested_cell(poses[cr.pose_id], name, unit) for name, col, unit in columns}
            if cr.error is not None:
                status = cr.error.value
            elif force is None or residual is None or length is None:
                status = _unsolved_reason(cr).value
            elif any(v is None for v in coords.values()):
                # An explicit pose that lacks a coordinate the range varies: the pose record really
                # lacks that field. No CLI run reaches this: preflight checks the pose names, and a
                # pose that runs has every independent coordinate, the varied ones among them.
                status = Reason.MISSING_FIELD.value
            else:
                status = STATUS_OK
            rows.append(
                {
                    "candidate_id": cand.id,
                    "pose_id": cr.pose_id,
                    "pose_index": index,
                    "time_s": _cell_number(times.get(cr.pose_id)),
                    **{col: _cell_number(v) for col, v in coords.items()},
                    "force_N": _cell_number(force),
                    "length_m": _cell_number(length),
                    "residual_Nm": _cell_number(residual),
                    "status": status,
                    "source": cr.source.value,
                }
            )
    return rows


COUPLED_SERIES_STATUS = "per_joint_residuals_see_per_pose_csv"
COUPLED_SERIES_APPROXIMATE = "approximate_bounded_fit_not_required_force"
COUPLED_SET_NOT_SOLVED = "coupled_set_not_solved"


def _coupled_series_rows(run: RunResult) -> list[dict]:
    """The coupled table: one row per actuator and pose (poses outer, actuators in case order),
    with the coupled force and the actuator's length.

    ``residual_Nm`` is always empty: a coupled residual belongs to a joint, not to an actuator,
    so ranking or plotting it per actuator would mean nothing. ``status`` says so
    (``COUPLED_SERIES_STATUS``) when the numbers exist; it is never ``ok``. When the force or the
    length is unknown the status names the reason (the pose's or candidate's error, else the first
    diagnostic of the solution). ``source`` is the coupled solution's own.
    """
    case = run.case
    times = {p.id: p.time_s for p in case.poses}
    poses = {p.id: p for p in case.poses}
    columns = coordinate_columns(case)
    rows: list[dict] = []
    for index, (pose_id, pose) in enumerate(_slots(run)):
        for j, cand in enumerate(case.candidates):
            cr = pose.candidates[j] if pose is not None and j < len(pose.candidates) else None
            sol = None if pose is None or pose.error is not None else pose.coupled
            force = None if sol is None else sol.forces_N[j]
            length = None if cr is None or cr.error is not None or cr.geometry is None else cr.geometry.length_m
            coords = {col: _requested_cell(poses[pose_id], name, unit) for name, col, unit in columns}
            if pose is None:
                status = Reason.CANCELLED.value
            elif pose.error is not None:
                status = pose.error.value
            elif cr is not None and cr.error is not None:
                status = cr.error.value
            elif sol is None:  # a coupled run solves every pose that has candidates: a griplab bug
                status = Reason.INTERNAL_INCONSISTENCY.value
            elif any(c.error is not None for c in pose.candidates):
                # a healthy actuator of a set that was not solved: the failing actuator is named
                # in its own row and in the report, not repeated here
                status = COUPLED_SET_NOT_SOLVED
            elif force is None or length is None:
                # an unsolved set carries its diagnostics; with none recorded the cause is not modelled
                # (the same fallback as multijoint.evaluate_coupled)
                status = (sol.diagnostics[0] if sol.diagnostics else Reason.NOT_MODELLED).value
            elif any(v is None for v in coords.values()):
                # an explicit pose that ran but lacks a coordinate the range varies; as in
                # series_rows, no CLI run reaches this, because a pose that runs has every
                # independent coordinate
                status = Reason.MISSING_FIELD.value
            elif sol.status == STATUS_APPROXIMATE:
                # the force is the bounded fit, not what the joints need: never the exact-row status
                status = COUPLED_SERIES_APPROXIMATE
            else:
                status = COUPLED_SERIES_STATUS
            if sol is not None and sol.source is not None:
                source = sol.source
            elif cr is not None:  # every CandidateResult producer sets source
                source = cr.source
            else:  # a failed or unreached pose: no claim beyond the backend's
                source = weakest_source((cand.source, run.source))
            rows.append(
                {
                    "candidate_id": cand.id,
                    "pose_id": pose_id,
                    "pose_index": index,
                    "time_s": _cell_number(times.get(pose_id)),
                    **{col: _cell_number(v) for col, v in coords.items()},
                    "force_N": _cell_number(force),
                    "length_m": _cell_number(length),
                    "residual_Nm": "",
                    "status": status,
                    "source": source.value,
                }
            )
    return rows


def _cell_number(value: float | None):
    return "" if value is None else value
