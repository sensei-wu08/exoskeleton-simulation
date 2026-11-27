"""Feasibility-filtered candidate comparison and run-to-run differences (G8.5-G8.7)."""
import copy
import math

import pytest

from griplab.core.analytic import PlanarFinger
from griplab.core.case import parse_case
from griplab.core.compare import (
    LABEL, Comparison, compare_candidates, compare_runs, peak_force_N, refine_pose_range,
)
from griplab.core.feasibility import UNMODELLED
from griplab.core.solver1d import ForceSolution
from griplab.core.states import Check, Execution, Feasibility, GripLabError, Outcome, Reason, Source
from griplab.core.sweep import CandidateSummary
from griplab.pipeline import run_pipeline
from griplab.results import CandidateResult, PoseResult, RunResult
from fixtures.planar import FLIP_GRID, planar_sweep_raw

SYN = Source.SYNTHETIC_FIXTURE


def summary(cid, peak=None, stroke=None, feas=Feasibility.FEASIBLE, source=SYN, pull=None,
            checks=(), warnings=(), reasons=(), n_solved=None, n_poses=3, n_failed=0):
    """A hand-made summary. ``peak`` is the push, ``pull`` an optional pull magnitude.

    By default a summary with a known maximum is complete (every pose solved) and one without
    is not (no pose solved), so only the tests about incompleteness set the counts."""
    if n_solved is None:
        n_solved = n_poses if (peak is not None or pull is not None) else 0
    return CandidateSummary(
        candidate_id=cid, n_poses=n_poses, n_failed=n_failed, max_push_N=peak, max_pull_N=pull,
        min_length_m=None, max_length_m=None, stroke_m=stroke, worst_residual_Nm=None,
        worst_residual_pose=None, direction_changes=(), max_length_rate_m_per_s=None,
        speed_reason=Reason.NOT_TIMED, checks=tuple(checks), warnings=tuple(warnings),
        feasibility=feas, sampling_note="discrete samples only; no continuous-motion guarantee",
        source=source, reasons=tuple(reasons), n_solved=n_solved,
    )


def feasible(cid="feasible", peak=5.0, stroke=0.01, **kw):
    return summary(cid, peak, stroke, **kw)


def unassessed(cid="unassessed", peak=1.0, stroke=0.01, **kw):
    return summary(cid, peak, stroke, Feasibility.UNASSESSED, **kw)


def infeasible(cid="infeasible", peak=0.5, stroke=0.01, **kw):
    kw.setdefault("reasons", (Reason.FORCE_LIMIT_EXCEEDED,))  # a real run always records why
    return summary(cid, peak, stroke, Feasibility.INFEASIBLE, **kw)


# ------------------------------------------------------------------ compare_candidates


def test_unassessed_never_ranked_as_winner():
    c = compare_candidates([feasible(peak=5), unassessed(peak=1), infeasible(peak=0.5)])
    assert c.ranked == ("feasible",) and c.unassessed == ("unassessed",) and "infeasible" in c.ineligible
    assert c.label == "best among tested candidates" == LABEL
    assert c.objective == "min_peak_force"
    assert isinstance(c, Comparison)


def test_ranked_by_peak_ascending_and_peak_is_the_larger_of_push_and_pull():
    a = summary("a", 3.0, 0.01, pull=9.0)  # peak 9
    b = summary("b", 4.0, 0.01)  # peak 4
    c = summary("c", None, 0.01, pull=6.0)  # peak 6 (no push)
    assert compare_candidates([a, b, c]).ranked == ("b", "c", "a")
    assert peak_force_N(a) == 9.0 and peak_force_N(summary("z")) is None


def test_tiebreak_on_stroke():
    c = compare_candidates([feasible("long", 5.0, 0.04), feasible("short", 5.0, 0.01)])
    assert c.ranked == ("short", "long")


def test_none_stroke_sorts_after_any_number_and_full_ties_keep_input_order():
    c = compare_candidates([
        feasible("unknown-stroke", 5.0, None), feasible("known", 5.0, 0.09),
        feasible("tie-1", 7.0, 0.01), feasible("tie-2", 7.0, 0.01),
    ])
    assert c.ranked == ("known", "unknown-stroke", "tie-1", "tie-2")


def test_a_feasible_summary_with_an_unknown_peak_is_unassessed_never_ranked():
    # Ruling 15: no solved force means the peak is unknown; an unknown never wins
    c = compare_candidates([feasible("five", 5.0), feasible("none", None)])
    assert c.ranked == ("five",) and c.unassessed == ("none",)
    assert compare_candidates([feasible("none", None)]).ranked == ()


def test_zero_feasible_gives_an_empty_ranking():
    c = compare_candidates([unassessed(), infeasible()])
    assert c.ranked == () and c.unassessed == ("unassessed",) and list(c.ineligible) == ["infeasible"]
    assert c.label == "best among tested candidates"  # the label never changes
    assert compare_candidates([]).ranked == ()


def test_not_applicable_goes_to_unassessed():
    na = summary("na", 1.0, 0.01, Feasibility.NOT_APPLICABLE)
    c = compare_candidates([feasible(), na])
    assert c.ranked == ("feasible",) and c.unassessed == ("na",)


def test_ineligible_reasons_come_from_the_failing_checks_and_the_warnings():
    fail = Check("force_limit", Outcome.FAIL, 25.0, 20.0, "N", Reason.FORCE_LIMIT_EXCEEDED)
    ok = Check("stroke", Outcome.PASS)
    c = compare_candidates([
        summary("by-check", 1.0, 0.01, Feasibility.INFEASIBLE, checks=(ok, fail)),
        infeasible("by-pose", reasons=(Reason.DIRECTION_NOT_ALLOWED, Reason.DIRECTION_NOT_ALLOWED)),
        summary("by-warning", 1.0, 0.01, Feasibility.INFEASIBLE,
                warnings=((Reason.ZERO_LEVERAGE, "grid-0003: no solved force"),
                          (Reason.FORCE_DIRECTION_CHANGE, "grid-0004"))),
    ])
    assert c.ineligible["by-check"] == (Reason.FORCE_LIMIT_EXCEEDED,)
    assert c.ineligible["by-pose"] == (Reason.DIRECTION_NOT_ALLOWED,)  # de-duplicated
    # a direction change is a warning about a flip, not a cause of infeasibility
    assert c.ineligible["by-warning"] == (Reason.ZERO_LEVERAGE,)


def test_recorded_reasons_win_over_checks_and_warnings():
    # an errored pose's error is a warning here, but it is not why the candidate is infeasible
    fail = Check("force_limit", Outcome.FAIL, 25.0, 20.0, "N", Reason.FORCE_LIMIT_EXCEEDED)
    s = infeasible("c", reasons=(Reason.DIRECTION_NOT_ALLOWED,), checks=(fail,),
                   warnings=((Reason.MISSING_FIELD, "grid-0002: no solved force"),))
    assert compare_candidates([s]).ineligible["c"] == (Reason.DIRECTION_NOT_ALLOWED,)


def test_an_infeasible_summary_with_no_reason_is_refused_not_given_an_invented_one():
    bare = summary("bare", 1.0, 0.01, Feasibility.INFEASIBLE)  # no reasons, checks or warnings
    with pytest.raises(GripLabError) as ei:
        compare_candidates([feasible(), bare])
    assert ei.value.reason is Reason.INVALID_INPUT and "bare" in ei.value.message
    # only a direction-change warning is not a cause either
    flip_only = summary("flip", 1.0, 0.01, Feasibility.INFEASIBLE,
                        warnings=((Reason.FORCE_DIRECTION_CHANGE, "grid-0004"),))
    with pytest.raises(GripLabError):
        compare_candidates([flip_only])


def test_an_all_zero_force_candidate_has_a_zero_peak_not_none():
    zero = summary("zero", None, 0.01, n_solved=3)  # three solved poses, none pushes or pulls
    unknown = summary("unknown", None, 0.01, n_solved=0)  # no pose has a solved force
    assert peak_force_N(zero) == 0.0 and peak_force_N(unknown) is None
    assert peak_force_N(summary("p", 2.0, 0.01, n_solved=3)) == 2.0
    c = compare_candidates([feasible("five", 5.0, n_solved=3), zero])
    assert c.ranked == ("zero", "five")


def test_compare_runs_zero_peak_change_is_zero_and_unsolved_is_none():
    z = lambda: hand_run([("g1", 0.0, {"c": None})], [summary("c", None, 0.01, n_solved=1, n_poses=1)])  # noqa: E731
    assert compare_runs(z(), z())["c"]["peak_force_change_N"] == 0.0
    grown = hand_run([("g1", 0.0, {"c": None})], [summary("c", 4.0, 0.01, n_solved=1, n_poses=1)])
    assert compare_runs(z(), grown)["c"]["peak_force_change_N"] == 4.0
    none = hand_run([("g1", 0.0, {"c": None})], [summary("c", None, 0.01, n_solved=0)])
    assert compare_runs(none, grown)["c"]["peak_force_change_N"] is None
    assert compare_runs(z(), none)["c"]["peak_force_change_N"] is None


def test_summarise_candidate_counts_solved_poses():
    from griplab.core.case import Tolerances
    from griplab.core.sweep import summarise_candidate
    from griplab.core.actuator import ActuatorGeometry
    coords = ("MCP2_flex", "PIP_flex", "DIP_flex")
    geom = ActuatorGeometry("c", coords, (0.0, 0.0, 0.0), (0.04, 0.0, 0.0), 0.04, (1.0, 0.0, 0.0),
                            (0.0, 0.01, 0.0), (0.0, 0.0, 0.0), Check("cross_check", Outcome.PASS), (),
                            Source.SYNTHETIC_FIXTURE)
    zero_run = [CandidateResult("c", f"p{i}", geom, ForceSolution("PIP_flex", 0.0, 0.01, 0.0, "none", 0.0, 0.0,
                                Feasibility.FEASIBLE, None, "s"), [Check("force_limit", Outcome.PASS, 0.0, None, "N")],
                                Feasibility.FEASIBLE) for i in range(2)]
    unsolved = [CandidateResult("c", "p9", error=Reason.MISSING_FIELD, message="x")]
    s = summarise_candidate("c", zero_run, {}, "independent_grid", None, Tolerances())
    assert s.n_solved == 2 and s.max_push_N is None and s.max_pull_N is None and peak_force_N(s) == 0.0
    u = summarise_candidate("c", unsolved, {}, "independent_grid", None, Tolerances())
    assert u.n_solved == 0 and peak_force_N(u) is None


def test_rationale_names_objective_eligibility_unresolved_checks_and_the_source():
    r = compare_candidates([feasible(source=SYN)]).rationale
    assert "min_peak_force" in r and "Only feasible candidates are ranked" in r
    assert "unassessed and infeasible are not" in r
    assert "speed rating on a timed coordinated path" in r  # CP4 I1: speed is part of feasibility
    for name in UNMODELLED:
        assert name in r
    assert "physical_validation unassessed" in r
    assert "sources: synthetic_fixture" in r


def test_rationale_names_the_weakest_source_across_candidates():
    comp = compare_candidates([feasible("a", source=Source.COMPUTED), feasible("b", source=SYN)])
    assert "sources: synthetic_fixture" in comp.rationale
    only_computed = compare_candidates([feasible("a", source=Source.COMPUTED)])
    assert "sources: computed" in only_computed.rationale
    none = compare_candidates([feasible("a", source=None)])
    assert "sources: not recorded" in none.rationale


@pytest.mark.parametrize("objective", ["min_stroke", "", "MIN_PEAK_FORCE", None])
def test_invalid_objective_is_rejected(objective):
    with pytest.raises(GripLabError) as ei:
        compare_candidates([feasible()], objective=objective)
    assert ei.value.reason is Reason.INVALID_INPUT and ei.value.field == "objective"


def test_compare_does_not_mutate_or_reorder_its_input():
    inputs = [infeasible("i"), feasible("f2", 9.0), feasible("f1", 2.0)]
    before = list(inputs)
    compare_candidates(inputs)
    assert inputs == before


# ------------------------------------------------------------------ refine_pose_range


def test_refine_halves_step():
    refined = refine_pose_range(FLIP_GRID, 2)
    assert refined["vary"]["PIP_flex"]["step"] == 2.5
    assert refined["vary"]["PIP_flex"]["start"] == 0 and refined["vary"]["PIP_flex"]["stop"] == 90
    assert refined["mode"] == "independent_grid" and refined["base"] == "ref"


def test_refine_does_not_mutate_its_input_and_returns_a_new_dict():
    original = copy.deepcopy(FLIP_GRID)
    refined = refine_pose_range(original, 2)
    assert original == FLIP_GRID and refined is not original
    refined["vary"]["PIP_flex"]["unit"] = "rad"
    assert original["vary"]["PIP_flex"]["unit"] == "deg"  # no shared nested objects
    assert refine_pose_range(original, 1) == original and refine_pose_range(original, 1) is not original


def test_refine_divides_every_grid_step():
    grid = {"base": "ref", "mode": "independent_grid", "vary": {
        "PIP_flex": {"start": 0, "stop": 90, "step": 6, "unit": "deg"},
        "DIP_flex": {"start": 0, "stop": 40, "step": 10, "unit": "deg"}}}
    v = refine_pose_range(grid, 3)["vary"]
    assert v["PIP_flex"]["step"] == 2 and v["DIP_flex"]["step"] == pytest.approx(10 / 3)


def test_refine_coordinated_keeps_the_old_samples_on_the_new_path():
    # (n-1)*factor + 1, so linspace(start, stop, n) is a subset of the finer path
    path = {"base": "ref", "mode": "coordinated", "samples": 5, "duration_s": 2,
            "vary": {"PIP_flex": {"start": 0, "stop": 90, "unit": "deg"}}}
    fine = refine_pose_range(path, 2)
    assert fine["samples"] == 9 and fine["duration_s"] == 2 and "step" not in fine["vary"]["PIP_flex"]
    assert path["samples"] == 5  # input untouched
    import numpy as np
    coarse_pts, fine_pts = np.linspace(0, 90, 5), np.linspace(0, 90, 9)
    assert all(np.isclose(fine_pts[::2], coarse_pts))


@pytest.mark.parametrize("factor", [0, -1, 1.5, 2.0, True, False, None, "2"])
def test_refine_rejects_a_bad_factor(factor):
    with pytest.raises(GripLabError) as ei:
        refine_pose_range(FLIP_GRID, factor)
    assert ei.value.reason is Reason.INVALID_INPUT and ei.value.field == "factor"


@pytest.mark.parametrize("mutate,field", [
    (lambda r: r.pop("vary"), "pose_range.vary"),
    (lambda r: r.update(mode="spiral"), "pose_range.mode"),
    (lambda r: r["vary"]["PIP_flex"].pop("step"), "pose_range.vary.PIP_flex.step"),
    (lambda r: r["vary"]["PIP_flex"].update(step="5"), "pose_range.vary.PIP_flex.step"),
    (lambda r: r["vary"]["PIP_flex"].update(step=0), "pose_range.vary.PIP_flex.step"),
])
def test_refine_rejects_a_malformed_range_with_the_field(mutate, field):
    bad = copy.deepcopy(FLIP_GRID)
    mutate(bad)
    with pytest.raises(GripLabError) as ei:
        refine_pose_range(bad, 2)
    assert ei.value.reason is Reason.INVALID_INPUT and ei.value.field == field


def test_refine_rejects_bad_coordinated_samples():
    path = {"base": "ref", "mode": "coordinated", "samples": 1,
            "vary": {"PIP_flex": {"start": 0, "stop": 90, "unit": "deg"}}}
    with pytest.raises(GripLabError) as ei:
        refine_pose_range(path, 2)
    assert ei.value.field == "pose_range.samples"


# ------------------------------------------------------------------ compare_runs


def run_planar(step):
    pose_range = copy.deepcopy(FLIP_GRID)
    pose_range["vary"]["PIP_flex"]["step"] = step
    return run_pipeline(parse_case(planar_sweep_raw(pose_range=pose_range)), PlanarFinger())


def test_compare_runs_reports_peak_stroke_and_new_flip_poses():
    coarse, fine = run_planar(5), run_planar(2.5)
    out = compare_runs(coarse, fine)
    assert list(out) == ["planar-1"]
    d = out["planar-1"]
    assert set(d) == {"peak_force_change_N", "stroke_change_m", "new_direction_change_poses",
                      "new_zero_leverage_poses", "incomplete", "incomplete_reason"}
    assert d["incomplete"] is False and d["incomplete_reason"] is None
    cs, fs = coarse.summaries[0], fine.summaries[0]
    assert d["peak_force_change_N"] == pytest.approx(peak_force_N(fs) - peak_force_N(cs))
    assert d["stroke_change_m"] == pytest.approx(fs.stroke_m - cs.stroke_m)
    # the coarse run flips at 35 deg, the fine one at 32.5 deg: the same crossing seen on a finer
    # grid. It lies inside the coarse change interval (30, 35], so it is NOT new.
    assert cs.direction_changes == ("grid-0008",)
    assert fs.direction_changes == ("grid-0014",)
    assert d["new_direction_change_poses"] == ()
    assert d["new_zero_leverage_poses"] == ()


def test_compare_runs_with_an_identical_run_changes_nothing():
    a, b = run_planar(5), run_planar(5)
    d = compare_runs(a, b)["planar-1"]
    assert d["peak_force_change_N"] == 0.0 and d["stroke_change_m"] == 0.0
    assert d["new_direction_change_poses"] == () and d["new_zero_leverage_poses"] == ()


def hand_run(cands_by_pose, summaries):
    """A RunResult built by hand: ``cands_by_pose`` is [(pose_id, PIP rad, {cand: reason|None})]."""
    poses = []
    for pose_id, pip, per_cand in cands_by_pose:
        results = []
        for cid, reason in per_cand.items():
            sol = ForceSolution("PIP_flex", 0.1, 0.01, None if reason else 1.0, None if reason else "push",
                                0.0 if reason else 0.1, 0.1, Feasibility.INFEASIBLE if reason else Feasibility.FEASIBLE,
                                reason, "ideal fixed supports")
            results.append(CandidateResult(cid, pose_id, solution=sol))
        poses.append(PoseResult(pose_id, {"PIP_flex": pip, "MCP2_flex": 0.0}, None, None, results, None, None, None, None))
    return RunResult(case=None, source=SYN, execution=Execution.COMPLETED, poses=poses,
                     summaries=summaries, comparison=None, logs=[])


def test_new_zero_leverage_poses_match_by_requested_values_not_ids():
    ZL = Reason.ZERO_LEVERAGE
    coarse = hand_run([("grid-0001", 0.0, {"c": None}), ("grid-0002", 0.5, {"c": ZL})], [feasible("c", 3.0, 0.01)])
    fine = hand_run(
        [("grid-0001", 0.0, {"c": None}), ("grid-0002", 0.25, {"c": ZL}), ("grid-0003", 0.5 + 1e-12, {"c": ZL}),
         ("grid-0004", 0.75, {"c": ZL})],
        [feasible("c", 8.0, 0.02)],
    )
    d = compare_runs(coarse, fine)["c"]
    # 0.5 rad is in both runs (different ids, values within 1e-9); 0.25 and 0.75 are new
    assert d["new_zero_leverage_poses"] == ("grid-0002", "grid-0004")
    assert d["peak_force_change_N"] == 5.0 and d["stroke_change_m"] == pytest.approx(0.01)


def dir_run(points, directions, cid="c", changes=None):
    """A hand-made run whose solved poses have the given force directions (None = unsolved).

    ``points`` is [(pose_id, {coord: rad})]. The summary's ``direction_changes`` are worked out
    from the directions unless ``changes`` is given."""
    poses, last, found = [], None, []
    for (pose_id, req), direction in zip(points, directions, strict=True):
        if direction is None:
            sol = ForceSolution("PIP_flex", 0.1, 0.0, None, None, None, None, Feasibility.UNASSESSED,
                                Reason.ZERO_LEVERAGE, "ideal fixed supports")
        else:
            sol = ForceSolution("PIP_flex", 0.1, 0.01, 1.0 if direction == "push" else -1.0, direction,
                                0.0, 0.1, Feasibility.FEASIBLE, None, "ideal fixed supports")
            if last is not None and direction != last:
                found.append(pose_id)
            last = direction
        poses.append(PoseResult(pose_id, dict(req), None, None, [CandidateResult(cid, pose_id, solution=sol)],
                                None, None, None, None))
    base = summary(cid, 3.0, 0.01)
    base = CandidateSummary(**{**base.__dict__, "direction_changes": tuple(found if changes is None else changes)})
    return RunResult(case=None, source=SYN, execution=Execution.COMPLETED, poses=poses,
                     summaries=[base], comparison=None, logs=[])


def pip(*values):
    return [(f"g{i + 1}", {"PIP_flex": v}) for i, v in enumerate(values)]


def test_a_crossing_that_only_moved_is_not_new():
    # coarse: push at 0.0 and 0.5, pull at 1.0 -> change at 1.0, interval [0.5, 1.0]
    coarse = dir_run(pip(0.0, 0.5, 1.0), ["push", "push", "pull"])
    # fine: the same crossing found at 0.75, inside that interval
    fine = dir_run(pip(0.0, 0.25, 0.5, 0.75, 1.0), ["push", "push", "push", "pull", "pull"])
    assert coarse.summaries[0].direction_changes == ("g3",) and fine.summaries[0].direction_changes == ("g4",)
    assert compare_runs(coarse, fine)["c"]["new_direction_change_poses"] == ()


def test_a_crossing_pair_the_coarse_step_misses_is_new():
    # the coarse samples all push, so the coarse run has no change at all; between them the finer
    # run sees the force flip to pull and flip back (two crossings), and both are new
    coarse = dir_run(pip(0.0, 0.5, 1.0), ["push", "push", "push"])
    fine = dir_run(pip(0.0, 0.25, 0.5, 0.75, 1.0), ["push", "pull", "push", "push", "push"])
    assert coarse.summaries[0].direction_changes == ()
    assert fine.summaries[0].direction_changes == ("g2", "g3")
    assert compare_runs(coarse, fine)["c"]["new_direction_change_poses"] == ("g2", "g3")


def test_only_the_fine_change_outside_every_coarse_interval_is_new():
    # coarse: change at 0.5, interval [0.0, 0.5]. fine: a change at 0.25 (inside) and one at 0.9
    coarse = dir_run(pip(0.0, 0.5, 1.0), ["push", "pull", "pull"])
    fine = dir_run(pip(0.0, 0.25, 0.5, 0.9, 1.0), ["push", "pull", "pull", "push", "push"])
    assert compare_runs(coarse, fine)["c"]["new_direction_change_poses"] == ("g4",)


def test_the_coarse_interval_is_closed_at_both_ends_within_tolerance():
    coarse = dir_run(pip(0.0, 0.5, 1.0), ["push", "pull", "pull"])  # interval [0.0, 0.5]
    on_the_end = dir_run(pip(0.0, 0.5 + 1e-12, 1.0), ["push", "pull", "pull"])
    on_the_start = dir_run(pip(0.5, -1e-12, 1.0), ["push", "pull", "pull"])
    outside = dir_run(pip(0.0, 0.5 + 1e-6, 1.0), ["push", "pull", "pull"])
    assert compare_runs(coarse, on_the_end)["c"]["new_direction_change_poses"] == ()
    assert compare_runs(coarse, on_the_start)["c"]["new_direction_change_poses"] == ()
    assert compare_runs(coarse, outside)["c"]["new_direction_change_poses"] == ("g2",)


def test_the_coarse_interval_runs_from_the_previous_solved_pose_not_the_previous_pose():
    # the pose at 0.25 is unsolved, so the change at 0.5 is measured from 0.0
    coarse = dir_run(pip(0.0, 0.25, 0.5), ["push", None, "pull"])
    assert coarse.summaries[0].direction_changes == ("g3",)
    fine = dir_run(pip(0.0, 0.2, 0.5), ["push", "pull", "pull"])
    assert compare_runs(coarse, fine)["c"]["new_direction_change_poses"] == ()  # 0.2 is inside [0.0, 0.5]


def test_the_interval_is_a_per_coordinate_bounding_box_on_a_multi_coordinate_grid():
    def pts(*pairs):
        return [(f"g{i + 1}", {"PIP_flex": a, "DIP_flex": b}) for i, (a, b) in enumerate(pairs)]

    # coarse change at (1.0, 0.0), reached from (0.0, 1.0): box PIP [0, 1] x DIP [0, 1]
    coarse = dir_run(pts((0.0, 1.0), (1.0, 0.0), (1.0, 1.0)), ["push", "pull", "pull"])
    assert coarse.summaries[0].direction_changes == ("g2",)
    inside = dir_run(pts((0.0, 1.0), (0.4, 0.6), (1.0, 1.0)), ["push", "pull", "pull"])
    outside_on_dip = dir_run(pts((0.0, 1.0), (0.4, 1.5), (1.0, 1.0)), ["push", "pull", "pull"])
    assert compare_runs(coarse, inside)["c"]["new_direction_change_poses"] == ()
    assert compare_runs(coarse, outside_on_dip)["c"]["new_direction_change_poses"] == ("g2",)


def test_a_change_pose_with_no_previous_solved_pose_in_the_run_is_matched_by_value():
    # a hand-made summary that names a change pose the run's solutions do not support: fall back to
    # the pose's own values (a one-point interval), as before
    coarse = dir_run(pip(0.5, 0.6), ["push", "push"], changes=("g1",))
    fine = dir_run(pip(0.5 + 1e-12, 0.7), ["push", "push"], changes=("g1", "g2"))
    assert compare_runs(coarse, fine)["c"]["new_direction_change_poses"] == ("g2",)


def test_new_direction_change_poses_match_by_requested_values():
    cs = summary("c", 3.0, 0.01)
    fs = summary("c", 3.0, 0.01)
    cs = CandidateSummary(**{**cs.__dict__, "direction_changes": ("grid-0002",)})
    fs = CandidateSummary(**{**fs.__dict__, "direction_changes": ("grid-0003", "grid-0005")})
    coarse = hand_run([("grid-0001", 0.0, {"c": None}), ("grid-0002", 0.5, {"c": None})], [cs])
    fine = hand_run([("grid-0001", 0.0, {"c": None}), ("grid-0002", 0.25, {"c": None}),
                     ("grid-0003", 0.5, {"c": None}), ("grid-0005", 0.9, {"c": None})], [fs])
    assert compare_runs(coarse, fine)["c"]["new_direction_change_poses"] == ("grid-0005",)


def test_compare_runs_unknown_peak_or_stroke_is_none_never_zero():
    coarse = hand_run([("g1", 0.0, {"c": None})], [summary("c", None, None)])
    fine = hand_run([("g1", 0.0, {"c": None})], [summary("c", 4.0, 0.02)])
    d = compare_runs(coarse, fine)["c"]
    assert d["peak_force_change_N"] is None and d["stroke_change_m"] is None


def test_compare_runs_candidate_in_only_one_run_is_reported_with_none_values():
    coarse = hand_run([("g1", 0.0, {"a": None})], [feasible("a", 3.0, 0.01)])
    fine = hand_run([("g1", 0.0, {"a": None, "b": None})], [feasible("a", 3.0, 0.01), feasible("b", 3.0, 0.01)])
    out = compare_runs(coarse, fine)
    assert out["b"] == {"peak_force_change_N": None, "stroke_change_m": None,
                        "new_direction_change_poses": None, "new_zero_leverage_poses": None,
                        "incomplete": True, "incomplete_reason": "candidate is present in only one run"}
    assert out["a"]["peak_force_change_N"] == 0.0
    assert list(compare_runs(fine, coarse)) == ["a", "b"] and compare_runs(fine, coarse)["b"]["stroke_change_m"] is None


def test_peak_force_change_is_finite():
    d = compare_runs(run_planar(5), run_planar(2.5))["planar-1"]
    assert math.isfinite(d["peak_force_change_N"])


def _pair(coarse_summary, fine_summary):
    coarse = hand_run([("g1", 0.0, {"c": None})], [coarse_summary])
    fine = hand_run([("g1", 0.0, {"c": None})], [fine_summary])
    return compare_runs(coarse, fine)["c"]


def test_compare_runs_incomplete_run_gives_no_numeric_change_and_says_why():  # CP4 M5
    complete = summary("c", 4.0, 0.02)
    for bad in (
        summary("c", 3.0, 0.01, n_failed=2),            # failed poses or candidate errors
        summary("c", 3.0, 0.01, n_solved=2),            # a pose with no solved force, no error
    ):
        for d in (_pair(bad, complete), _pair(complete, bad)):
            assert d["peak_force_change_N"] is None and d["stroke_change_m"] is None
            assert d["incomplete"] is True and d["incomplete_reason"]
    d = _pair(summary("c", 3.0, 0.01, n_failed=2), complete)
    assert "coarse" in d["incomplete_reason"] and "fine" not in d["incomplete_reason"]
    both = _pair(summary("c", 3.0, 0.01, n_failed=2), summary("c", 4.0, 0.02, n_failed=1))
    assert "coarse" in both["incomplete_reason"] and "fine" in both["incomplete_reason"]
    assert _pair(complete, complete)["incomplete"] is False  # a complete pair is still compared
    assert _pair(complete, summary("c", 5.0, 0.03))["peak_force_change_N"] == 1.0


def test_compare_runs_incomplete_run_keeps_the_event_lists():  # CP4 M5
    # the events are facts about poses that were observed; only the numeric changes are withheld
    d = _pair(summary("c", 3.0, 0.01, n_failed=1), summary("c", 4.0, 0.02))
    assert d["new_direction_change_poses"] == () and d["new_zero_leverage_poses"] == ()


def test_compare_runs_real_runs_with_a_failed_pose_are_incomplete():  # CP4 M5
    wide = {"id": "wide", "max_push": 1000, "max_pull": 1000, "force_unit": "N", "min_length": 0,
            "max_length": 1000, "stroke": 1000, "length_unit": "mm", "speed": None,
            "source": "synthetic_test_only"}

    def run(stop):
        pr = copy.deepcopy(FLIP_GRID)
        pr["vary"]["PIP_flex"].update(start=80, stop=stop, step=10)
        return run_pipeline(parse_case(planar_sweep_raw(hardware=wide, pose_range=pr)), PlanarFinger())

    ok, with_failure = run(90), run(100)  # 100 deg is outside the finger's range
    assert with_failure.summaries[0].n_failed == 1
    d = compare_runs(ok, with_failure)["planar-1"]
    assert d["peak_force_change_N"] is None and d["stroke_change_m"] is None and d["incomplete"] is True
