"""Feasibility-filtered candidate comparison and run-to-run differences (G8.5-G8.7). No opensim.

``compare_candidates`` ranks the candidates of one run. Only FEASIBLE candidates are ranked;
an INFEASIBLE one is listed as ineligible with its reasons, and an UNASSESSED one (or a
NOT_APPLICABLE one, which has no modelled result to judge) is listed as unassessed. Neither
group is ever ranked, so an unknown never wins. The winner is "best among tested candidates":
the best of the ones the user supplied, on the sampled poses, by one objective, with every
physical check still unresolved. The rationale says so, and names the weakest source label
among the candidates (hard rule 2).

``refine_pose_range`` makes the finer ``pose_range`` and ``compare_runs`` reports what the finer
run saw that the coarser one did not (a direction change outside every coarser change interval,
a zero-leverage pose the coarser run did not sample as such): the answer to "was the sampling step too coarse?".
"""

from __future__ import annotations

import copy
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass

from griplab.core.feasibility import UNMODELLED
from griplab.core.states import Feasibility, GripLabError, Outcome, Reason
from griplab.core.sweep import MODES, CandidateSummary, solved_direction, weakest_source
from griplab.results import RunResult

LABEL = "best among tested candidates"
OBJECTIVES = ("min_peak_force",)
POSE_MATCH_TOL_RAD = 1e-9


@dataclass(frozen=True)
class Comparison:
    """The ranking of one run's candidates.

    ``ranked`` is best first and holds feasible candidates only. ``ineligible`` maps each
    infeasible candidate to the reasons it is infeasible (never empty). ``unassessed`` lists
    the candidates that could not be judged. ``label`` is always ``LABEL``.
    """

    objective: str
    ranked: tuple[str, ...]
    ineligible: dict[str, tuple[Reason, ...]]
    unassessed: tuple[str, ...]
    label: str
    rationale: str


def peak_force_N(summary: CandidateSummary) -> float | None:
    """The larger of the largest push and the largest pull.

    A candidate whose solved forces are all a real 0 has a peak of 0.0; None only when no pose
    has a solved force (the peak is unknown)."""
    if summary.max_push_N is None and summary.max_pull_N is None:
        return 0.0 if summary.n_solved > 0 else None
    return max(summary.max_push_N or 0.0, summary.max_pull_N or 0.0)


def _ineligible_reasons(s: CandidateSummary) -> tuple[Reason, ...]:
    """Why an infeasible candidate is out: the summary's own ``reasons`` when it has any, else
    (a hand-made summary) its failing checks and the causes of any unsolved pose (a
    direction-change warning is not a cause). A real run always
    records one; a summary that records none is refused rather than given an invented reason."""
    if s.reasons:  # the summary's own record is the authority; nothing else is added to it
        return tuple(dict.fromkeys(s.reasons))
    seen: dict[Reason, None] = {}
    for c in s.checks:
        if c.outcome is Outcome.FAIL and c.reason is not None:
            seen.setdefault(c.reason)
    for reason, _ in s.warnings:
        if reason is not Reason.FORCE_DIRECTION_CHANGE:
            seen.setdefault(reason)
    if not seen:
        raise GripLabError(
            Reason.INVALID_INPUT,
            f"candidate {s.candidate_id!r} is infeasible but its summary records no reason",
            "summaries",
        )
    return tuple(seen)


def _rationale(objective: str, summaries: Sequence[CandidateSummary]) -> str:
    source = weakest_source(s.source for s in summaries)
    shown = "not recorded" if source is None else source.value
    return (
        f"objective {objective}: the smallest peak force, max(max_push_N, max_pull_N), then the "
        "smallest stroke. Only feasible candidates are ranked; unassessed and infeasible are not. "
        "Feasible means every modelled check passed: each pose's checks, the whole-motion force "
        "limit and stroke, and the speed rating on a timed coordinated path (an unrated speed on "
        "a timed path is unassessed, so such a candidate is not ranked). "
        "The result is the best of the candidates supplied, on discrete sampled poses. Not "
        f"modelled, so unresolved: {', '.join(UNMODELLED)}; physical_validation unassessed. "
        f"sources: {shown}."
    )


def compare_candidates(
    summaries: Sequence[CandidateSummary], objective: str = "min_peak_force"
) -> Comparison:
    """Rank ``summaries`` (see the module docstring).

    A feasible summary whose peak is unknown (no solved force) is listed as unassessed.
    Feasible candidates sort by ``max(max_push_N or 0, max_pull_N or 0)`` ascending, then by
    stroke ascending (an unknown stroke after any number); full ties keep the input order.
    Raises GripLabError(INVALID_INPUT, field ``objective``) for an unknown objective, and
    GripLabError(INVALID_INPUT, field ``summaries``) for an infeasible summary with no reason.
    """
    if objective not in OBJECTIVES:
        raise GripLabError(
            Reason.INVALID_INPUT, f"objective must be one of {OBJECTIVES}, got {objective!r}", "objective"
        )
    feasible, ineligible, unassessed = [], {}, []
    for s in summaries:
        if s.feasibility is Feasibility.FEASIBLE and peak_force_N(s) is None:
            unassessed.append(s.candidate_id)  # no solved force: the peak is unknown, never ranked
        elif s.feasibility is Feasibility.FEASIBLE:
            feasible.append(s)
        elif s.feasibility is Feasibility.INFEASIBLE:
            ineligible[s.candidate_id] = _ineligible_reasons(s)
        else:  # UNASSESSED, and NOT_APPLICABLE (nothing modelled to judge it by)
            unassessed.append(s.candidate_id)
    feasible.sort(
        key=lambda s: (peak_force_N(s), s.stroke_m is None, 0.0 if s.stroke_m is None else s.stroke_m)
    )
    return Comparison(
        objective=objective,
        ranked=tuple(s.candidate_id for s in feasible),
        ineligible=ineligible,
        unassessed=tuple(unassessed),
        label=LABEL,
        rationale=_rationale(objective, summaries),
    )


# ------------------------------------------------------------------ refine


def _bad(message: str, field: str) -> GripLabError:
    return GripLabError(Reason.INVALID_INPUT, message, field)


def refine_pose_range(pose_range: dict, factor: int) -> dict:
    """A new ``pose_range`` sampled ``factor`` times more finely; the input is never mutated.

    * ``independent_grid``: every ``step`` is divided by ``factor`` (5 deg becomes 2.5 deg), so
      every old grid point is still a grid point.
    * ``coordinated``: ``samples`` becomes ``(samples - 1) * factor + 1``, so every old sample
      stays on the new path and only new ones are added. (``samples * factor`` would move every
      sample, and a coarse-versus-fine comparison could no longer tell new poses from moved ones.)

    ``factor`` must be an int >= 1 (not a bool). Raises GripLabError(INVALID_INPUT) with the
    field for a bad factor or a malformed range; the range is otherwise validated by
    ``expand_pose_range`` when it is used.
    """
    if isinstance(factor, bool) or not isinstance(factor, int) or factor < 1:
        raise _bad(f"factor must be an integer >= 1, got {factor!r}", "factor")
    if not isinstance(pose_range, dict):
        raise _bad("expected an object", "pose_range")
    mode = pose_range.get("mode")
    if mode not in MODES:
        raise _bad(f"mode must be one of {MODES}, got {mode!r}", "pose_range.mode")
    vary = pose_range.get("vary")
    if not isinstance(vary, dict) or not vary:
        raise _bad("vary needs at least one coordinate", "pose_range.vary")
    out = copy.deepcopy(pose_range)
    if mode == "coordinated":
        samples = pose_range.get("samples")
        if isinstance(samples, bool) or not isinstance(samples, int) or samples < 2:
            raise _bad(f"samples must be an integer >= 2, got {samples!r}", "pose_range.samples")
        out["samples"] = (samples - 1) * factor + 1
        return out
    for name, entry in vary.items():
        path = f"pose_range.vary.{name}.step"
        step = entry.get("step") if isinstance(entry, dict) else None
        if isinstance(step, bool) or not isinstance(step, (int, float)) or not math.isfinite(step) or step <= 0:
            raise _bad(f"step must be a finite number > 0, got {step!r}", path)
        if factor > 1:
            out["vary"][name]["step"] = step / factor
    return out


# ------------------------------------------------------------------ compare two runs


def _requested(run: RunResult) -> dict[str, Mapping[str, float]]:
    return {p.pose_id: p.requested_rad for p in run.poses}


def _zero_leverage_poses(run: RunResult, candidate_id: str) -> tuple[str, ...]:
    return tuple(
        p.pose_id
        for p in run.poses
        if p.error is None
        for cr in p.candidates
        if cr.candidate_id == candidate_id
        and cr.error is None
        and cr.solution is not None
        and cr.solution.reason is Reason.ZERO_LEVERAGE
    )


def _same_values(a: Mapping[str, float] | None, b: Mapping[str, float] | None) -> bool:
    if a is None or b is None or a.keys() != b.keys():
        return False
    return all(abs(a[k] - b[k]) <= POSE_MATCH_TOL_RAD for k in a)


def _new_events(
    coarse_run: RunResult, coarse_ids: Sequence[str], fine_run: RunResult, fine_ids: Sequence[str]
) -> tuple[str, ...]:
    """Fine-run poses in ``fine_ids`` with no ``coarse_ids`` pose at the same requested values.
    Matched by value, not id: ids number a run's own poses and differ between resolutions.

    Used for zero leverage. That event belongs to a single pose (the transmission is near zero
    *there*), not to a transition between two samples, so it has no interval to bracket: a fine
    pose is new when the coarse run did not find zero leverage at that very pose."""
    coarse_at, fine_at = _requested(coarse_run), _requested(fine_run)
    return tuple(
        pid
        for pid in fine_ids
        if not any(_same_values(fine_at.get(pid), coarse_at.get(other)) for other in coarse_ids)
    )


def _solved_directions(run: RunResult, candidate_id: str) -> list[tuple[str, str]]:
    """``(pose_id, direction)`` for the candidate's solved push/pull poses, in run order: the
    same poses ``CandidateSummary.direction_changes`` is measured over."""
    out = []
    for p in run.poses:
        if p.error is not None:
            continue
        cr = next((c for c in p.candidates if c.candidate_id == candidate_id), None)
        direction = None if cr is None else solved_direction(cr)
        if direction is not None:
            out.append((p.pose_id, direction))
    return out


def _change_intervals(run: RunResult, candidate_id: str, change_ids: Sequence[str]) -> list[dict]:
    """One per-coordinate bounding box for each direction change, in requested values (rad).

    A change at pose P is a flip somewhere between the previous *solved* pose and P, so its
    interval runs from that pose to P. For one varied coordinate the box is the closed range
    between the two values; for several it is the range per coordinate (the bounding box), so
    the interval does not follow the actual path. When the run holds no previous solved pose for
    P (a hand-made summary), the interval is P's own point."""
    at = _requested(run)
    solved = [pid for pid, _ in _solved_directions(run, candidate_id)]
    boxes = []
    for pid in change_ids:
        here = at.get(pid)
        if here is None:
            continue  # a change pose the run does not hold cannot bracket anything
        before = solved[solved.index(pid) - 1] if pid in solved and solved.index(pid) > 0 else None
        prev = at.get(before) if before is not None else None
        if prev is None or prev.keys() != here.keys():
            prev = here
        boxes.append({k: (min(here[k], prev[k]), max(here[k], prev[k])) for k in here})
    return boxes


def _inside(values: Mapping[str, float] | None, box: Mapping[str, tuple[float, float]]) -> bool:
    if values is None or values.keys() != box.keys():
        return False
    return all(lo - POSE_MATCH_TOL_RAD <= values[k] <= hi + POSE_MATCH_TOL_RAD for k, (lo, hi) in box.items())


def _new_direction_changes(
    coarse_run: RunResult, coarse: CandidateSummary, fine_run: RunResult, fine: CandidateSummary
) -> tuple[str, ...]:
    """Fine-run direction changes that no coarse-run change interval brackets.

    A crossing that merely moved (the coarse run flips between 30 and 35 deg, the fine run at
    32.5 deg) is the same crossing seen more closely, so it is not new. A fine change is new
    when it lies outside every coarse interval: the coarse samples on both sides of it agreed,
    so the coarse run saw no flip there (it stepped over a pair of crossings)."""
    boxes = _change_intervals(coarse_run, coarse.candidate_id, coarse.direction_changes)
    fine_at = _requested(fine_run)
    return tuple(
        pid
        for pid in fine.direction_changes
        if not any(_inside(fine_at.get(pid), box) for box in boxes)
    )


def _incomplete_note(label: str, s: CandidateSummary) -> str | None:
    """Why ``s`` is not a full set of solved poses, or None when every pose has a solved force."""
    unsolved = s.n_poses - s.n_solved
    if s.n_failed == 0 and unsolved <= 0:
        return None
    return (
        f"{label} run: {unsolved} of {s.n_poses} poses have no solved force "
        f"({s.n_failed} failed for this candidate)"
    )


def _difference(coarse_run, coarse: CandidateSummary, fine_run, fine: CandidateSummary) -> dict:
    notes = [n for n in (_incomplete_note("coarse", coarse), _incomplete_note("fine", fine)) if n]
    incomplete = bool(notes)
    cp, fp = peak_force_N(coarse), peak_force_N(fine)
    # A peak or stroke over only the solved poses is not comparable with another run's: a pose
    # missing from one side could hold the peak. Withhold the number and say why.
    no_number = incomplete or cp is None or fp is None
    return {
        "peak_force_change_N": None if no_number else fp - cp,
        "stroke_change_m": None
        if incomplete or coarse.stroke_m is None or fine.stroke_m is None
        else fine.stroke_m - coarse.stroke_m,
        "incomplete": incomplete,
        "incomplete_reason": "; ".join(notes) if notes else None,
        "new_direction_change_poses": _new_direction_changes(coarse_run, coarse, fine_run, fine),
        "new_zero_leverage_poses": _new_events(
            coarse_run,
            _zero_leverage_poses(coarse_run, coarse.candidate_id),
            fine_run,
            _zero_leverage_poses(fine_run, fine.candidate_id),
        ),
    }


_UNKNOWN_DIFFERENCE = {
    "peak_force_change_N": None,
    "stroke_change_m": None,
    "new_direction_change_poses": None,
    "new_zero_leverage_poses": None,
    "incomplete": True,
    "incomplete_reason": "candidate is present in only one run",
}


def compare_runs(coarse: RunResult, fine: RunResult) -> dict[str, dict]:
    """What the finer run found that the coarser one missed, per candidate id.

    Each value has ``peak_force_change_N`` (fine peak minus coarse peak) and ``stroke_change_m``
    (fine minus coarse), each None when either side is unknown, and
    ``new_direction_change_poses`` / ``new_zero_leverage_poses``, the fine-run pose ids of an
    event the coarse run did not see (all compared on requested coordinates, within 1e-9 rad):

    * A direction change is new only if no coarse-run change *interval* brackets it. A coarse
      change interval runs from the previous solved pose to the change pose, as a closed range
      for one varied coordinate and a per-coordinate bounding box for several. So a crossing that
      only moved (coarse flips between 30 and 35 deg, fine at 32.5 deg) is not new, while a pair
      of flips between two coarse samples that agreed is.
    * A zero-leverage pose (a solution reporting ZERO_LEVERAGE) is new when the coarse run has no
      zero-leverage pose at the same requested values. It belongs to one pose, not to a transition
      between two, so it has no interval to bracket.

    ``incomplete`` is True, with ``incomplete_reason`` naming the run(s), when either run has a
    pose with no solved force for the candidate (a failed pose, a candidate error or an unknown
    force). The peak and stroke are then maxima over the solved poses only and cannot be
    compared, so both changes are None; the event lists are still given (they are facts about
    poses that were observed). Otherwise ``incomplete`` is False and the reason None.

    A candidate present in only one run is still listed, with every value None and
    ``incomplete`` True: nothing can be compared, and nothing is invented. Order is the coarse
    run's candidates, then the rest.
    """
    by_coarse = {s.candidate_id: s for s in coarse.summaries}
    by_fine = {s.candidate_id: s for s in fine.summaries}
    out: dict[str, dict] = {}
    for cid in (*by_coarse, *(c for c in by_fine if c not in by_coarse)):
        if cid in by_coarse and cid in by_fine:
            out[cid] = _difference(coarse, by_coarse[cid], fine, by_fine[cid])
        else:
            out[cid] = dict(_UNKNOWN_DIFFERENCE)
    return out
