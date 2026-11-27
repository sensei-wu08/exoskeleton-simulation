"""Pose sweeps, sweep aggregation and plot-ready series (G8.1-G8.4, G8.8)."""
import copy
import json
import math
from pathlib import Path

import pytest

from griplab.core.actuator import ActuatorGeometry
from griplab.core.analytic import PlanarFinger
from griplab.core.case import NamedPose, load_case, parse_case
from griplab.core.solver1d import ForceSolution
from griplab.core.states import (
    Check, Feasibility, GripLabError, Outcome, Reason, Source,
)
from griplab.core.sweep import (
    MAX_EXPANDED_POSES, SAMPLING_NOTE, CandidateSummary, expand_pose_range, series_rows, summarise_candidate,
)
from griplab.pipeline import resolve_reference, run_pipeline
from griplab.report import build_report, write_bundle
from griplab.results import CandidateResult
from fixtures.planar import make_endpoints_coincident, planar_sweep_raw, raw_analytic
from fixtures.seeds import SYN

REPO = Path(__file__).resolve().parent.parent.parent
COORDS3 = ("MCP2_flex", "PIP_flex", "DIP_flex")

BASE = NamedPose(
    id="ref",
    values_rad={"MCP2_flex": math.radians(30), "PIP_flex": math.radians(45), "DIP_flex": math.radians(20)},
    source_values={"MCP2_flex": 30.0, "PIP_flex": 45.0, "DIP_flex": 20.0},
    source_unit="deg",
    time_s=None,
)
GRID = {"base": "ref", "mode": "independent_grid",
        "vary": {"PIP_flex": {"start": 0, "stop": 90, "step": 5, "unit": "deg"}}}


def sweep_raw(pose_range=None, hardware="keep", poses=None) -> dict:
    """The analytic case with a pose_range (base 'ref'), for expansion through parse_case."""
    raw = raw_analytic()
    if pose_range is not None:
        raw["pose_range"] = copy.deepcopy(pose_range)
    if hardware != "keep":
        raw["hardware"] = hardware
    if poses is not None:
        raw["poses"] = poses
    return raw


def expect_error(fn, field, reason=Reason.INVALID_INPUT):
    with pytest.raises(GripLabError) as ei:
        fn()
    assert ei.value.reason is reason, (ei.value.reason, ei.value.message)
    assert ei.value.field == field, (ei.value.field, ei.value.message)


# ------------------------------------------------------------------ expansion


def test_grid_expansion_ids_and_inclusive_stop():
    poses = expand_pose_range(BASE, GRID)
    assert len(poses) == 19
    assert [p.id for p in poses] == [f"grid-{i:04d}" for i in range(1, 20)]
    assert poses[-1].source_values["PIP_flex"] == 90.0
    assert poses[-1].values_rad["PIP_flex"] == pytest.approx(math.radians(90))
    assert [p.source_values["PIP_flex"] for p in poses] == [5.0 * i for i in range(19)]
    # the other coordinates are copied from the base, never defaulted
    assert all(p.values_rad["MCP2_flex"] == BASE.values_rad["MCP2_flex"] for p in poses)
    assert all(p.source_values["DIP_flex"] == 20.0 and p.source_unit == "deg" for p in poses)
    assert all(p.time_s is None for p in poses)


def test_grid_off_step_stop_is_not_included():
    gr = {**GRID, "vary": {"PIP_flex": {"start": 0, "stop": 12, "step": 5, "unit": "deg"}}}
    assert [p.source_values["PIP_flex"] for p in expand_pose_range(BASE, gr)] == [0.0, 5.0, 10.0]


def test_grid_float_step_reaches_stop_without_drift():
    gr = {**GRID, "vary": {"PIP_flex": {"start": 0, "stop": 0.3, "step": 0.1, "unit": "deg"}}}
    values = [p.source_values["PIP_flex"] for p in expand_pose_range(BASE, gr)]
    assert len(values) == 4 and values[-1] == 0.3  # 0.1 * 3 = 0.30000000000000004, snapped


def test_grid_is_a_cartesian_product_in_dict_order():
    gr = {**GRID, "vary": {"PIP_flex": {"start": 0, "stop": 10, "step": 10, "unit": "deg"},
                           "DIP_flex": {"start": 0, "stop": 2, "step": 1, "unit": "deg"}}}
    poses = expand_pose_range(BASE, gr)
    pairs = [(p.source_values["PIP_flex"], p.source_values["DIP_flex"]) for p in poses]
    assert pairs == [(0.0, 0.0), (0.0, 1.0), (0.0, 2.0), (10.0, 0.0), (10.0, 1.0), (10.0, 2.0)]
    assert [p.id for p in poses] == [f"grid-{i:04d}" for i in range(1, 7)]


def test_coordinated_times():
    pr = {"base": "ref", "mode": "coordinated", "samples": 5, "duration_s": 2,
          "vary": {"PIP_flex": {"start": 0, "stop": 90, "unit": "deg"}}}
    poses = expand_pose_range(BASE, pr)
    assert [p.time_s for p in poses] == pytest.approx([0, 0.5, 1, 1.5, 2])
    assert [p.id for p in poses] == [f"path-{i:04d}" for i in range(1, 6)]
    assert [p.source_values["PIP_flex"] for p in poses] == pytest.approx([0, 22.5, 45, 67.5, 90])


def test_coordinated_coordinates_step_together_and_without_duration_are_untimed():
    pr = {"base": "ref", "mode": "coordinated", "samples": 3,
          "vary": {"PIP_flex": {"start": 0, "stop": 90, "unit": "deg"},
                   "DIP_flex": {"start": 10, "stop": 30, "unit": "deg"}}}
    poses = expand_pose_range(BASE, pr)
    assert [(p.source_values["PIP_flex"], p.source_values["DIP_flex"]) for p in poses] == [
        (0.0, 10.0), (45.0, 20.0), (90.0, 30.0)]
    assert all(p.time_s is None for p in poses)


def test_varied_values_use_their_own_unit_and_keep_the_base_unit_in_source_values():
    gr = {**GRID, "vary": {"PIP_flex": {"start": 0, "stop": math.pi / 2, "step": math.pi / 4, "unit": "rad"}}}
    poses = expand_pose_range(BASE, gr)
    assert [p.values_rad["PIP_flex"] for p in poses] == pytest.approx([0, math.pi / 4, math.pi / 2])
    assert [p.source_values["PIP_flex"] for p in poses] == pytest.approx([0, 45, 90])
    assert all(p.source_unit == "deg" for p in poses)

    rad_base = NamedPose("ref", {"PIP_flex": 0.5}, {"PIP_flex": 0.5}, "rad", None)
    gd = {"base": "ref", "mode": "independent_grid",
          "vary": {"PIP_flex": {"start": 0, "stop": 90, "step": 90, "unit": "deg"}}}
    poses = expand_pose_range(rad_base, gd)
    assert poses[1].source_unit == "rad"
    assert poses[1].source_values["PIP_flex"] == pytest.approx(math.pi / 2)
    assert poses[1].values_rad["PIP_flex"] == pytest.approx(math.pi / 2)


@pytest.mark.parametrize(
    "mutate, field, reason",
    [
        (lambda p: p.update(mode="spiral"), "pose_range.mode", Reason.INVALID_INPUT),
        (lambda p: p.pop("mode"), "pose_range.mode", Reason.MISSING_FIELD),
        (lambda p: p.pop("vary"), "pose_range.vary", Reason.MISSING_FIELD),
        (lambda p: p.update(vary={}), "pose_range.vary", Reason.INVALID_INPUT),
        (lambda p: p.update(extra=1), "pose_range.extra", Reason.INVALID_INPUT),
        (lambda p: p.update(samples=3), "pose_range.samples", Reason.INVALID_INPUT),
        (lambda p: p.update(duration_s=1), "pose_range.duration_s", Reason.INVALID_INPUT),
        (lambda p: p["vary"]["PIP_flex"].pop("step"), "pose_range.vary.PIP_flex.step", Reason.MISSING_FIELD),
        (lambda p: p["vary"]["PIP_flex"].update(step=0), "pose_range.vary.PIP_flex.step", Reason.INVALID_INPUT),
        (lambda p: p["vary"]["PIP_flex"].update(step=-5), "pose_range.vary.PIP_flex.step", Reason.INVALID_INPUT),
        (lambda p: p["vary"]["PIP_flex"].update(step=True), "pose_range.vary.PIP_flex.step", Reason.NON_FINITE),
        (lambda p: p["vary"]["PIP_flex"].update(step="5"), "pose_range.vary.PIP_flex.step", Reason.INVALID_INPUT),
        (lambda p: p["vary"]["PIP_flex"].update(start=100), "pose_range.vary.PIP_flex.start", Reason.INVALID_INPUT),
        (lambda p: p["vary"]["PIP_flex"].update(unit="grad"), "pose_range.vary.PIP_flex.unit", Reason.UNIT_UNKNOWN),
        (lambda p: p["vary"]["PIP_flex"].update(unit=None), "pose_range.vary.PIP_flex.unit", Reason.UNIT_UNKNOWN),
        (lambda p: p["vary"]["PIP_flex"].update(bogus=1), "pose_range.vary.PIP_flex.bogus", Reason.INVALID_INPUT),
        (lambda p: p["vary"]["PIP_flex"].update(start=None), "pose_range.vary.PIP_flex.start", Reason.NON_FINITE),
        (lambda p: p.update(vary={"PIP_flex": 5}), "pose_range.vary.PIP_flex", Reason.INVALID_INPUT),
        (lambda p: p.update(base="other"), "pose_range.base", Reason.INVALID_INPUT),
        (lambda p: p.update(vary={"nope": {"start": 0, "stop": 1, "step": 1, "unit": "deg"}}), "pose_range.vary.nope", Reason.INVALID_INPUT),
        (lambda p: p["vary"]["PIP_flex"].update(step=1e-12), "pose_range.vary.PIP_flex.step", Reason.INVALID_INPUT),
    ],
)
def test_grid_validation(mutate, field, reason):
    pr = copy.deepcopy(GRID)
    mutate(pr)
    expect_error(lambda: expand_pose_range(BASE, pr), field, reason)


@pytest.mark.parametrize(
    "mutate, field, reason",
    [
        (lambda p: p.pop("samples"), "pose_range.samples", Reason.MISSING_FIELD),
        (lambda p: p.update(samples=1), "pose_range.samples", Reason.INVALID_INPUT),
        (lambda p: p.update(samples=2.5), "pose_range.samples", Reason.INVALID_INPUT),
        (lambda p: p.update(samples=True), "pose_range.samples", Reason.INVALID_INPUT),
        (lambda p: p.update(duration_s=-1), "pose_range.duration_s", Reason.INVALID_INPUT),
        (lambda p: p.update(duration_s=0), "pose_range.duration_s", Reason.INVALID_INPUT),
        (lambda p: p.update(duration_s=-0.0), "pose_range.duration_s", Reason.INVALID_INPUT),
        (lambda p: p.update(duration_s="2"), "pose_range.duration_s", Reason.INVALID_INPUT),
        (lambda p: p["vary"]["PIP_flex"].update(step=5), "pose_range.vary.PIP_flex.step",
         Reason.INVALID_INPUT),
        (lambda p: p["vary"]["PIP_flex"].pop("stop"), "pose_range.vary.PIP_flex.stop",
         Reason.MISSING_FIELD),
    ],
)
def test_coordinated_validation(mutate, field, reason):
    pr = {"base": "ref", "mode": "coordinated", "samples": 5, "duration_s": 2,
          "vary": {"PIP_flex": {"start": 0, "stop": 90, "unit": "deg"}}}
    mutate(pr)
    expect_error(lambda: expand_pose_range(BASE, pr), field, reason)


def test_a_non_dict_pose_range_is_rejected():
    expect_error(lambda: expand_pose_range(BASE, [1, 2]), "pose_range")


# ------------------------------------------------------------------ parse_case integration


def vary_a_coordinate_the_base_lacks(raw: dict) -> None:
    """Drop DIP_flex from the base pose, then ask the range to vary it."""
    del raw["poses"][0]["values"]["DIP_flex"]
    raw["pose_range"]["vary"]["DIP_flex"] = {"start": 0, "stop": 1, "step": 1, "unit": "deg"}


def test_parse_case_appends_expanded_poses_after_explicit_ones_and_keeps_raw():
    raw = sweep_raw(GRID | {"vary": {"PIP_flex": {"start": 0, "stop": 90, "step": 5, "unit": "deg"}}})
    before = copy.deepcopy(raw)
    case = parse_case(raw)
    assert [p.id for p in case.poses][:2] == ["ref", "grid-0001"] and len(case.poses) == 20
    assert case.pose_range == before["pose_range"]  # the raw range stays in the snapshot
    assert case.raw == before and len(case.raw["poses"]) == 1
    assert raw == before


def test_failed_poses_never_claim_more_than_the_backend_had():
    # A candidate declared "computed" on the analytic backend whose poses all fail: the
    # placeholders carry the weaker of the declared mount and the run's source.
    raw = sweep_raw(GRID | {"vary": {"PIP_flex": {"start": 0, "stop": 10, "step": 10, "unit": "deg"}}})
    raw["candidates"][0]["source"] = "computed"
    for pose in raw["poses"]:
        del pose["values"]["DIP_flex"]  # every pose then fails with missing_field
    run = run_pipeline(parse_case(raw), PlanarFinger())
    assert run.source is Source.SYNTHETIC_FIXTURE
    assert all(p.error is Reason.MISSING_FIELD for p in run.poses)
    (s,) = run.summaries
    assert s.n_failed == s.n_poses == 3
    assert s.source is Source.SYNTHETIC_FIXTURE
    rows = series_rows(run)
    assert len(rows) == 3 and all(r["source"] == "synthetic_fixture" for r in rows)


def test_grid_cap_counts_values_after_the_floor():
    at_cap = {**GRID, "vary": {"PIP_flex": {"start": 0, "stop": MAX_EXPANDED_POSES - 0.5, "step": 1,
                                           "unit": "deg"}}}
    assert len(expand_pose_range(BASE, at_cap)) == MAX_EXPANDED_POSES  # span 9999.5 -> 10000 values
    over = {**GRID, "vary": {"PIP_flex": {"start": 0, "stop": MAX_EXPANDED_POSES, "step": 1, "unit": "deg"}}}
    expect_error(lambda: expand_pose_range(BASE, over), "pose_range.vary.PIP_flex.step")


def test_parse_case_missing_base_is_a_missing_field():
    raw = sweep_raw(GRID | {"vary": {"PIP_flex": {"start": 0, "stop": 10, "step": 5, "unit": "deg"}}})
    del raw["pose_range"]["base"]
    expect_error(lambda: parse_case(raw), "pose_range.base", Reason.MISSING_FIELD)


def test_parse_case_without_pose_range_is_unchanged():
    assert len(parse_case(raw_analytic()).poses) == 1


@pytest.mark.parametrize(
    "mutate, field",
    [
        (lambda r: r["pose_range"].update(base="nope"), "pose_range.base"),
        (vary_a_coordinate_the_base_lacks, "pose_range.vary.DIP_flex"),
        (lambda r: r["poses"].append({"id": "grid-0003", "unit": "deg", "time_s": None,
                                      "values": dict(r["poses"][0]["values"])}), "pose_range"),
        (lambda r: r["pose_range"].update(mode="nope"), "pose_range.mode"),
    ],
)
def test_parse_case_rejects_bad_ranges_with_the_field(mutate, field):
    raw = sweep_raw(GRID | {"vary": {"PIP_flex": {"start": 0, "stop": 90, "step": 30, "unit": "deg"}}})
    mutate(raw)
    expect_error(lambda: parse_case(raw), field)


# ------------------------------------------------------------------ summaries (hand-made results)


def geometry(length, source=Source.SYNTHETIC_FIXTURE) -> ActuatorGeometry:
    ok = Check("cross_check", Outcome.PASS)
    return ActuatorGeometry("c", COORDS3, (0.0, 0.0, 0.0), (length, 0.0, 0.0), length,
                            (1.0, 0.0, 0.0), (0.0, 0.01, 0.0), (0.0, 0.0, 0.0), ok, (), source)


def solution(force, residual=0.0, direction=None, feas=Feasibility.FEASIBLE, reason=None):
    if direction is None and force is not None:
        direction = "none" if force == 0 else ("push" if force > 0 else "pull")
    return ForceSolution("PIP_flex", 0.1, 0.01, force, direction, None if force is None else 0.1,
                         residual, feas, reason, "ideal fixed supports")


def force_check(force, limit=20.0):
    if force is None:
        return Check("force_limit", Outcome.UNASSESSED, None, None, "N", Reason.LOAD_UNKNOWN)
    if force == 0 or abs(force) <= limit:
        return Check("force_limit", Outcome.PASS, force, limit, "N")
    return Check("force_limit", Outcome.FAIL, force, limit, "N", Reason.FORCE_LIMIT_EXCEEDED)


def result(pose_id, force, length, residual=0.0, feas=Feasibility.FEASIBLE, source=Source.SYNTHETIC_FIXTURE,
           direction=None, limit=20.0):
    chk = force_check(force, limit)
    if chk.outcome is Outcome.FAIL:
        feas = Feasibility.INFEASIBLE
    return CandidateResult(
        "c", pose_id, geometry(length, source), solution(force, residual, direction), [chk], feas,
        source=source,
    )


def failed(pose_id, reason=Reason.MISSING_FIELD):
    return CandidateResult("c", pose_id, error=reason, message="boom", source=Source.SYNTHETIC_FIXTURE)


def ids(n):
    return [f"p{i}" for i in range(n)]


def test_aggregates_reconcile_with_records():  # G8.3
    fs = [1.0, -2.0, -3.5, 0.5]
    Ls = [0.040, 0.055, 0.050, 0.045]
    results = [result(f"p{i}", f, L, residual=0.001 * (i + 1)) for i, (f, L) in enumerate(zip(fs, Ls))]
    times = {r.pose_id: None for r in results}
    s = summarise_candidate("c", results, times, "independent_grid", SYN)
    assert s.stroke_m == pytest.approx(max(Ls) - min(Ls)) and s.max_pull_N == pytest.approx(max(-f for f in fs if f < 0))
    assert s.max_push_N == pytest.approx(1.0) and s.min_length_m == min(Ls) and s.max_length_m == max(Ls)
    assert s.n_poses == 4 and s.n_failed == 0
    assert s.worst_residual_Nm == pytest.approx(0.004) and s.worst_residual_pose == "p3"
    assert s.candidate_id == "c" and s.sampling_note == "discrete samples only; no continuous-motion guarantee"
    assert SAMPLING_NOTE == s.sampling_note
    stroke = next(c for c in s.checks if c.name == "stroke")
    assert stroke.outcome is Outcome.PASS and stroke.value == pytest.approx(0.015)
    assert s.feasibility is Feasibility.FEASIBLE
    assert isinstance(s, CandidateSummary)


def test_no_push_or_no_pull_is_none_not_zero():
    results = [result("a", 1.0, 0.04), result("b", 2.0, 0.05)]
    s = summarise_candidate("c", results, {}, "independent_grid", SYN)
    assert s.max_pull_N is None and s.max_push_N == 2.0


def test_worst_residual_is_the_largest_magnitude_signed():
    results = [result("a", 1.0, 0.04, residual=0.002), result("b", 2.0, 0.05, residual=-0.003)]
    s = summarise_candidate("c", results, {}, "independent_grid", SYN)
    assert s.worst_residual_Nm == pytest.approx(-0.003) and s.worst_residual_pose == "b"


def test_failed_pose_is_counted_and_excluded_from_the_aggregates_with_a_warning():
    results = [result("a", 1.0, 0.04), failed("b"), result("c", -1.0, 0.05)]
    s = summarise_candidate("c", results, {}, "independent_grid", SYN)
    assert s.n_poses == 3 and s.n_failed == 1
    assert s.stroke_m == pytest.approx(0.01)
    warned = [(r, m) for r, m in s.warnings if r is Reason.MISSING_FIELD]
    assert warned and "b" in warned[0][1]


def test_summary_unassessed_if_any_pose_failed():
    results = [result("a", 1.0, 0.04), failed("b"), result("c", -1.0, 0.05)]
    s = summarise_candidate("c", results, {}, "independent_grid", SYN)
    assert s.feasibility is Feasibility.UNASSESSED
    stroke = next(c for c in s.checks if c.name == "stroke")
    assert stroke.outcome is Outcome.UNASSESSED and stroke.reason is Reason.MISSING_FIELD
    force = next(c for c in s.checks if c.name == "force_limit")
    assert force.outcome is Outcome.UNASSESSED  # unknown at the failed pose: a passing worst is not enough


def test_summary_infeasible_beats_unassessed():
    results = [result("a", 25.0, 0.04), failed("b")]
    s = summarise_candidate("c", results, {}, "independent_grid", SYN)
    assert s.feasibility is Feasibility.INFEASIBLE
    force = next(c for c in s.checks if c.name == "force_limit")
    assert force.outcome is Outcome.FAIL and force.value == 25.0 and force.threshold == 20.0
    assert "a" in (force.message or "")


def test_summary_infeasible_from_a_per_pose_infeasible_even_when_checks_pass():
    r = result("a", 1.0, 0.04, feas=Feasibility.INFEASIBLE)
    s = summarise_candidate("c", [r, result("b", 1.0, 0.05)], {}, "independent_grid", SYN)
    assert s.feasibility is Feasibility.INFEASIBLE


def test_summary_infeasible_from_stroke_fail():
    results = [result("a", 1.0, 0.020), result("b", 1.0, 0.0705)]  # stroke 0.0505 > 0.05
    s = summarise_candidate("c", results, {}, "independent_grid", SYN)
    stroke = next(c for c in s.checks if c.name == "stroke")
    assert stroke.outcome is Outcome.FAIL and s.feasibility is Feasibility.INFEASIBLE


def test_summary_unassessed_when_the_hardware_is_unknown():
    results = [result("a", 1.0, 0.04), result("b", 1.0, 0.05)]
    s = summarise_candidate("c", results, {}, "independent_grid", None)
    stroke = next(c for c in s.checks if c.name == "stroke")
    assert stroke.outcome is Outcome.UNASSESSED and stroke.reason is Reason.MISSING_FIELD
    assert s.feasibility is Feasibility.UNASSESSED


def test_unsolved_pose_without_error_is_also_a_warning_and_unassessed():
    unknown = CandidateResult("c", "b", geometry(0.05), solution(None, None, None, Feasibility.UNASSESSED,
                              Reason.LOAD_UNKNOWN), [force_check(None)], Feasibility.UNASSESSED,
                              source=Source.SYNTHETIC_FIXTURE)
    s = summarise_candidate("c", [result("a", 1.0, 0.04), unknown], {}, "independent_grid", SYN)
    assert s.n_failed == 0 and s.feasibility is Feasibility.UNASSESSED
    assert any(r is Reason.LOAD_UNKNOWN and "b" in m for r, m in s.warnings)


def test_untimed_has_no_speed():  # G8.8
    results = [result("a", 1.0, 0.04), result("b", 1.0, 0.05)]
    s = summarise_candidate("c", results, {"a": None, "b": None}, "independent_grid", SYN)
    assert s.max_length_rate_m_per_s is None and s.speed_reason is Reason.NOT_TIMED
    s = summarise_candidate("c", results, {"a": None, "b": None}, "coordinated", SYN)
    assert s.max_length_rate_m_per_s is None and s.speed_reason is Reason.NOT_TIMED
    # timed poses in a grid are still not a path: no speed
    s = summarise_candidate("c", results, {"a": 0.0, "b": 1.0}, "independent_grid", SYN)
    assert s.max_length_rate_m_per_s is None and s.speed_reason is Reason.NOT_TIMED


def test_single_pose_speed_not_applicable():
    s = summarise_candidate("c", [result("a", 1.0, 0.04)], {"a": 0.0}, "coordinated", SYN)
    assert s.max_length_rate_m_per_s is None and s.speed_reason is Reason.SINGLE_POSE
    stroke = next(c for c in s.checks if c.name == "stroke")
    assert stroke.outcome is Outcome.NOT_APPLICABLE
    assert s.stroke_m is None and s.feasibility is Feasibility.FEASIBLE  # no stroke from one pose


def test_coordinated_speed_is_max_abs_dl_over_dt():
    results = [result("a", 1.0, 0.040), result("b", 1.0, 0.050), result("c", 1.0, 0.049)]
    times = {"a": 0.0, "b": 1.0, "c": 3.0}  # rates 0.010 and 0.0005
    s = summarise_candidate("c", results, times, "coordinated", SYN)
    assert s.max_length_rate_m_per_s == pytest.approx(0.010) and s.speed_reason is None


def test_speed_skips_non_positive_time_steps_and_never_divides_by_zero():
    results = [result("a", 1.0, 0.040), result("b", 1.0, 0.050), result("c", 1.0, 0.052)]
    s = summarise_candidate("c", results, {"a": 1.0, "b": 1.0, "c": 3.0}, "coordinated", SYN)
    assert s.max_length_rate_m_per_s == pytest.approx(0.001)  # only the (b, c) pair has dt > 0
    s = summarise_candidate("c", results, {"a": 1.0, "b": 1.0, "c": 1.0}, "coordinated", SYN)
    assert s.max_length_rate_m_per_s is None and s.speed_reason is Reason.NOT_TIMED
    s = summarise_candidate("c", results, {"a": 2.0, "b": 1.0, "c": 0.5}, "coordinated", SYN)
    assert s.max_length_rate_m_per_s is None and s.speed_reason is Reason.NOT_TIMED


def test_speed_ignores_poses_not_in_pose_times_and_unknown_when_a_timed_pose_failed():
    results = [result("x", 1.0, 0.100), result("a", 1.0, 0.040), result("b", 1.0, 0.050)]
    s = summarise_candidate("c", results, {"a": 0.0, "b": 1.0}, "coordinated", SYN)
    assert s.max_length_rate_m_per_s == pytest.approx(0.010)  # explicit untimed "x" is not on the path
    results = [result("a", 1.0, 0.040), failed("b"), result("c", 1.0, 0.050)]
    s = summarise_candidate("c", results, {"a": 0.0, "b": 1.0, "c": 2.0}, "coordinated", SYN)
    assert s.max_length_rate_m_per_s is None and s.speed_reason is Reason.MISSING_FIELD


def _speed_check(s):
    (c,) = [c for c in s.checks if c.name == "speed"]
    return c


def test_speed_over_the_rating_makes_the_summary_infeasible():  # CP4 I1
    from dataclasses import replace
    results = [result("a", 1.0, 0.040), result("b", 1.0, 0.050)]
    hw = replace(SYN, speed_m_per_s=0.001)  # 1 mm/s against a 0.010 m/s path
    s = summarise_candidate("c", results, {"a": 0.0, "b": 1.0}, "coordinated", hw)
    c = _speed_check(s)
    assert c.outcome is Outcome.FAIL and c.reason is Reason.SPEED_EXCEEDED
    assert c.value == pytest.approx(0.010) and c.threshold == 0.001
    assert s.feasibility is Feasibility.INFEASIBLE and Reason.SPEED_EXCEEDED in s.reasons


def test_timed_path_with_no_speed_rating_is_unassessed():  # CP4 I1
    results = [result("a", 1.0, 0.040), result("b", 1.0, 0.050)]
    s = summarise_candidate("c", results, {"a": 0.0, "b": 1.0}, "coordinated", SYN)  # SYN: speed None
    c = _speed_check(s)
    assert c.outcome is Outcome.UNASSESSED and c.reason is Reason.LIMIT_UNKNOWN
    assert s.feasibility is Feasibility.UNASSESSED and s.reasons == ()


def test_speed_without_hardware_is_missing_field():
    results = [result("a", 1.0, 0.040), result("b", 1.0, 0.050)]
    s = summarise_candidate("c", results, {"a": 0.0, "b": 1.0}, "coordinated", None)  # no hardware
    c = _speed_check(s)
    assert c.outcome is Outcome.UNASSESSED and c.reason is Reason.MISSING_FIELD
    assert c.message == "the case has no hardware profile"
    assert c.value == pytest.approx(0.010)  # the rate is still reported
    assert s.feasibility is Feasibility.UNASSESSED


def test_timed_path_under_the_speed_rating_passes():  # CP4 I1
    from dataclasses import replace
    results = [result("a", 1.0, 0.040), result("b", 1.0, 0.050)]
    hw = replace(SYN, speed_m_per_s=0.5)
    s = summarise_candidate("c", results, {"a": 0.0, "b": 1.0}, "coordinated", hw)
    c = _speed_check(s)
    assert c.outcome is Outcome.PASS and c.threshold == 0.5 and s.feasibility is Feasibility.FEASIBLE


def test_untimed_speed_check_is_not_applicable_and_changes_no_result():  # CP4 I1
    from dataclasses import replace
    results = [result("a", 1.0, 0.040), result("b", 1.0, 0.050)]
    for hw in (SYN, replace(SYN, speed_m_per_s=0.001)):  # a rating is never read without a rate
        s = summarise_candidate("c", results, {"a": None, "b": None}, "coordinated", hw)
        c = _speed_check(s)
        assert c.outcome is Outcome.NOT_APPLICABLE and c.reason is Reason.NOT_TIMED
        assert s.feasibility is Feasibility.FEASIBLE
    one = summarise_candidate("c", [results[0]], {"a": 0.0}, "coordinated", SYN)
    assert _speed_check(one).reason is Reason.SINGLE_POSE
    failed_mid = summarise_candidate(
        "c", [result("a", 1.0, 0.04), failed("b"), result("c", 1.0, 0.05)],
        {"a": 0.0, "b": 1.0, "c": 2.0}, "coordinated", SYN)
    assert _speed_check(failed_mid).outcome is Outcome.NOT_APPLICABLE
    assert _speed_check(failed_mid).reason is Reason.MISSING_FIELD


def test_direction_changes_follow_run_order_and_skip_none_and_unsolved():
    results = [
        result("a", 1.0, 0.04), result("z", 0.0, 0.04),  # zero demand: skipped, never a change
        result("b", 2.0, 0.04),                           # push after push (via the zero): none
        result("c", -1.0, 0.04),                          # change
        failed("d"),                                      # unsolved: skipped
        result("e", -2.0, 0.04),                          # same as c
        result("f", 3.0, 0.04),                           # change
    ]
    s = summarise_candidate("c", results, {}, "independent_grid", SYN)
    assert s.direction_changes == ("c", "f")
    (warn,) = [(r, m) for r, m in s.warnings if r is Reason.FORCE_DIRECTION_CHANGE]
    assert warn[1].startswith("c, f:")  # CP4 M1: the message says what the change is relative to
    assert "previous solved pose in run order" in warn[1]
    assert "wrap-around" in warn[1]  # a multi-coordinate grid can also change where it wraps
    assert not any(c.outcome is Outcome.FAIL for c in s.checks)


def test_direction_not_allowed_pose_still_counts_as_solved_for_changes():
    r2 = result("b", -1.0, 0.04, feas=Feasibility.INFEASIBLE, direction="pull")
    s = summarise_candidate("c", [result("a", 1.0, 0.04), r2], {}, "independent_grid", SYN)
    assert s.direction_changes == ("b",) and s.feasibility is Feasibility.INFEASIBLE


def test_summary_source_is_the_weakest_per_pose_source():
    results = [result("a", 1.0, 0.04, source=Source.COMPUTED), result("b", 1.0, 0.05, source=Source.COMPUTED)]
    assert summarise_candidate("c", results, {}, "independent_grid", None).source is Source.COMPUTED
    results.append(result("c", 1.0, 0.05, source=Source.SYNTHETIC_FIXTURE))
    assert summarise_candidate("c", results, {}, "independent_grid", None).source is Source.SYNTHETIC_FIXTURE
    assert summarise_candidate("c", [], {}, "independent_grid", None).source is None


def test_empty_results_are_unassessed_and_never_zero():
    s = summarise_candidate("c", [], {}, "independent_grid", SYN)
    assert s.n_poses == 0 and s.feasibility is Feasibility.UNASSESSED
    assert s.stroke_m is None and s.min_length_m is None and s.max_push_N is None


# ------------------------------------------------------------------ pipeline: planar flip, series, report


def test_direction_flip_reported():
    # Hand-checked 25 Nov: R_PIP = +0.00588 at 0, +0.00042 at 30, -0.00050 at 35, -0.01021 at 90 deg.
    case = parse_case(planar_sweep_raw())
    run = run_pipeline(case, PlanarFinger())
    by_pose = {p.pose_id: p.candidates[0] for p in run.poses}
    R = {k: by_pose[k].geometry.transmission_m_per_rad[1] for k in ("grid-0007", "grid-0008")}  # 30, 35 deg
    assert R["grid-0007"] > 0 > R["grid-0008"]  # the crossing is inside, not on a grid point
    results = [p.candidates[0] for p in run.poses]
    times = {p.id: p.time_s for p in case.poses}
    s = summarise_candidate("flip", results, times, "independent_grid", None)
    assert s.direction_changes and any(r is Reason.FORCE_DIRECTION_CHANGE for r, _ in s.warnings)
    assert "no continuous-motion guarantee" in s.sampling_note
    assert not any(c.outcome is Outcome.FAIL for c in s.checks) and s.feasibility is not Feasibility.INFEASIBLE
    assert s.direction_changes == ("grid-0008",)  # push to pull between 30 and 35 deg
    # the pipeline built the same summary (with its hardware, none here)
    assert run.summaries[0].direction_changes == s.direction_changes


def test_pipeline_fills_summaries_for_every_candidate():
    case = parse_case(sweep_raw(GRID | {"vary": {"PIP_flex": {"start": 0, "stop": 20, "step": 5, "unit": "deg"}}}))
    run = run_pipeline(case, PlanarFinger())
    (s,) = run.summaries
    assert isinstance(s, CandidateSummary) and s.candidate_id == "planar-1"
    assert s.n_poses == 6 and s.n_failed == 0
    assert s.source is Source.SYNTHETIC_FIXTURE  # analytic backend and synthetic hardware
    assert s.speed_reason is Reason.NOT_TIMED
    lengths = [p.candidates[0].geometry.length_m for p in run.poses]
    assert s.stroke_m == pytest.approx(max(lengths) - min(lengths))


def test_pipeline_pose_failure_becomes_a_failed_placeholder_in_the_summary():
    wide = {"id": "wide", "max_push": 1000, "max_pull": 1000, "force_unit": "N", "min_length": 0,
            "max_length": 1000, "stroke": 1000, "length_unit": "mm", "speed": None,
            "source": "synthetic_test_only"}  # every pose that solves is feasible
    raw = sweep_raw(GRID | {"vary": {"PIP_flex": {"start": 80, "stop": 100, "step": 10, "unit": "deg"}}},
                    hardware=wide)
    run = run_pipeline(parse_case(raw), PlanarFinger())  # 100 deg is out of the finger's range
    assert run.poses[-1].error is Reason.INVALID_INPUT
    assert all(p.candidates[0].feasibility is Feasibility.FEASIBLE for p in run.poses[:-1])
    (s,) = run.summaries
    assert s.n_poses == 4 and s.n_failed == 1 and s.feasibility is Feasibility.UNASSESSED
    assert s.source is Source.SYNTHETIC_FIXTURE


def test_pipeline_untimed_explicit_poses_are_ignored_for_coordinated_speed():
    raw = sweep_raw({"base": "ref", "mode": "coordinated", "samples": 3, "duration_s": 2,
                     "vary": {"PIP_flex": {"start": 0, "stop": 60, "unit": "deg"}}})
    run = run_pipeline(parse_case(raw), PlanarFinger())
    (s,) = run.summaries
    path = [p.candidates[0].geometry.length_m for p in run.poses[1:]]
    expected = max(abs(path[1] - path[0]), abs(path[2] - path[1])) / 1.0
    assert s.max_length_rate_m_per_s == pytest.approx(expected) and s.speed_reason is None


def test_pipeline_coordinated_without_duration_is_not_timed():
    raw = sweep_raw({"base": "ref", "mode": "coordinated", "samples": 3,
                     "vary": {"PIP_flex": {"start": 0, "stop": 60, "unit": "deg"}}})
    (s,) = run_pipeline(parse_case(raw), PlanarFinger()).summaries
    assert s.max_length_rate_m_per_s is None and s.speed_reason is Reason.NOT_TIMED


def test_failed_pose_retained_not_zero():  # G8.2
    raw = sweep_raw(GRID | {"vary": {"PIP_flex": {"start": 80, "stop": 100, "step": 10, "unit": "deg"}}})
    run = run_pipeline(parse_case(raw), PlanarFinger())
    (s,) = run.summaries
    rows = series_rows(run)
    assert s.n_failed == 1 and any(r["force_N"] == "" for r in rows)
    bad = [r for r in rows if r["force_N"] == ""]
    assert len(bad) == 1 and bad[0]["pose_id"] == "grid-0003"
    assert bad[0]["length_m"] == "" and bad[0]["residual_Nm"] == ""
    assert bad[0]["status"] == Reason.INVALID_INPUT.value  # names the reason


def test_series_rows_columns_and_values():
    raw = sweep_raw({"base": "ref", "mode": "coordinated", "samples": 3, "duration_s": 2,
                     "vary": {"PIP_flex": {"start": 0, "stop": 60, "unit": "deg"}}})
    run = run_pipeline(parse_case(raw), PlanarFinger())
    rows = series_rows(run)
    assert len(rows) == 4  # 1 explicit + 3 path, one candidate
    assert list(rows[0]) == ["candidate_id", "pose_id", "pose_index", "time_s", "PIP_flex_deg", "force_N",
                             "length_m", "residual_Nm", "status", "source"]
    assert [r["pose_index"] for r in rows] == [0, 1, 2, 3]
    assert rows[0]["time_s"] == "" and [r["time_s"] for r in rows[1:]] == pytest.approx([0, 1, 2])
    pose1 = run.poses[1].candidates[0]
    assert rows[1]["force_N"] == pose1.solution.force_N and rows[1]["length_m"] == pose1.geometry.length_m
    assert rows[1]["residual_Nm"] == pose1.solution.residual_Nm and rows[1]["status"] == "ok"
    assert all(r["source"] == Source.SYNTHETIC_FIXTURE.value for r in rows)


def test_series_has_one_requested_coordinate_column_per_varied_coordinate():
    raw = sweep_raw({"base": "ref", "mode": "independent_grid",
                     "vary": {"PIP_flex": {"start": 0, "stop": 20, "step": 10, "unit": "deg"},
                              "DIP_flex": {"start": 0, "stop": 5, "step": 5, "unit": "deg"}}})
    rows = series_rows(run_pipeline(parse_case(raw), PlanarFinger()))
    assert list(rows[0])[3:6] == ["time_s", "PIP_flex_deg", "DIP_flex_deg"]
    assert [(r["pose_id"], r["PIP_flex_deg"], r["DIP_flex_deg"]) for r in rows] == [
        ("ref", 0.0, 0.0), ("grid-0001", 0.0, 0.0), ("grid-0002", 0.0, 5.0), ("grid-0003", 10.0, 0.0),
        ("grid-0004", 10.0, 5.0), ("grid-0005", 20.0, 0.0), ("grid-0006", 20.0, 5.0)]


def test_series_without_a_pose_range_has_no_coordinate_columns():
    rows = series_rows(run_pipeline(parse_case(raw_analytic()), PlanarFinger()))
    assert list(rows[0]) == ["candidate_id", "pose_id", "pose_index", "time_s", "force_N", "length_m",
                             "residual_Nm", "status", "source"]


def test_series_coordinate_values_use_the_base_unit_and_the_explicit_pose_own_value():
    raw = sweep_raw({"base": "ref", "mode": "independent_grid",
                     "vary": {"PIP_flex": {"start": 0, "stop": math.pi / 2, "step": math.pi / 4, "unit": "rad"}}})
    raw["poses"].append({"id": "other", "unit": "rad", "time_s": None,
                         "values": {"MCP2_flex": 0, "PIP_flex": math.pi / 6, "DIP_flex": 0}})
    rows = series_rows(run_pipeline(parse_case(raw), PlanarFinger()))
    got = {r["pose_id"]: r["PIP_flex_deg"] for r in rows}
    # the base pose is in degrees, so the column is in degrees; the explicit pose given in radians
    # is shown in degrees too (converted once, from its own value)
    assert got["ref"] == 0.0 and got["other"] == pytest.approx(30.0)
    assert [got[f"grid-000{i}"] for i in (1, 2, 3)] == pytest.approx([0.0, 45.0, 90.0])


def test_series_coordinate_column_is_in_radians_for_a_radian_base():
    raw = sweep_raw({"base": "ref", "mode": "independent_grid",
                     "vary": {"PIP_flex": {"start": 0, "stop": 90, "step": 45, "unit": "deg"}}})
    raw["poses"][0] = {"id": "ref", "unit": "rad", "time_s": None, "values": {"MCP2_flex": 0, "PIP_flex": 0, "DIP_flex": 0}}
    rows = series_rows(run_pipeline(parse_case(raw), PlanarFinger()))
    assert "PIP_flex_rad" in rows[0] and "PIP_flex_deg" not in rows[0]
    assert [r["PIP_flex_rad"] for r in rows[1:]] == pytest.approx([0.0, math.pi / 4, math.pi / 2])


def test_series_failed_poses_keep_their_requested_coordinate():
    raw = sweep_raw(GRID | {"vary": {"PIP_flex": {"start": 80, "stop": 100, "step": 10, "unit": "deg"}}})
    rows = series_rows(run_pipeline(parse_case(raw), PlanarFinger()))
    (bad,) = [r for r in rows if r["force_N"] == ""]
    assert bad["pose_id"] == "grid-0003" and bad["PIP_flex_deg"] == 100.0  # asked for, not reached
    assert bad["status"] == Reason.INVALID_INPUT.value


def test_series_explicit_pose_lacking_the_coordinate_has_an_empty_cell_and_a_reason():
    raw = sweep_raw(GRID | {"vary": {"PIP_flex": {"start": 0, "stop": 10, "step": 10, "unit": "deg"}}})
    raw["poses"].append({"id": "bare", "unit": "deg", "time_s": None, "values": {"MCP2_flex": 0}})
    rows = series_rows(run_pipeline(parse_case(raw), PlanarFinger()))
    (bare,) = [r for r in rows if r["pose_id"] == "bare"]
    assert bare["PIP_flex_deg"] == ""  # never defaulted to 0
    assert bare["status"] not in ("", "ok")  # the row says why something is unknown
    others = [r for r in rows if r["pose_id"] != "bare"]
    assert all(r["PIP_flex_deg"] != "" for r in others)


def test_series_row_with_known_numbers_but_a_missing_coordinate_is_not_ok(monkeypatch):
    # the pose ran (so every number is known) yet lacks the varied coordinate: status names it
    import griplab.core.sweep as sweep
    raw = sweep_raw(GRID | {"vary": {"PIP_flex": {"start": 0, "stop": 10, "step": 10, "unit": "deg"}}})
    run = run_pipeline(parse_case(raw), PlanarFinger())
    ref = run.case.poses[0]
    stripped = NamedPose(ref.id, {k: v for k, v in ref.values_rad.items() if k != "PIP_flex"},
                         {k: v for k, v in ref.source_values.items() if k != "PIP_flex"}, ref.source_unit, ref.time_s)
    import dataclasses
    run.case = dataclasses.replace(run.case, poses=(stripped, *run.case.poses[1:]))
    rows = sweep.series_rows(run)
    assert rows[0]["PIP_flex_deg"] == "" and rows[0]["force_N"] != ""
    assert rows[0]["status"] == Reason.MISSING_FIELD.value
    assert rows[1]["status"] == "ok"


def test_series_unknown_force_carries_its_reason():
    raw = sweep_raw({"base": "ref", "mode": "independent_grid",
                     "vary": {"PIP_flex": {"start": 0, "stop": 10, "step": 10, "unit": "deg"}}})
    raw["load"] = None
    run = run_pipeline(parse_case(raw), PlanarFinger())
    rows = series_rows(run)
    assert rows and all(r["force_N"] == "" and r["residual_Nm"] == "" for r in rows)
    assert all(r["status"] == Reason.LOAD_UNKNOWN.value for r in rows)
    assert all(r["length_m"] != "" for r in rows)  # the geometry is known without a load


def test_write_bundle_refuses_a_series_row_with_an_empty_cell_and_no_reason(tmp_path):
    case = parse_case(raw_analytic())
    run = run_pipeline(case, PlanarFinger())
    report = build_report(run, run_id="r1", started_utc="a", finished_utc="b",
                          model_identity={}, environment={})
    bad = [{"candidate_id": "c", "pose_id": "p", "pose_index": 0, "time_s": "", "force_N": "",
            "length_m": 0.04, "residual_Nm": 0.0, "status": "ok", "source": "computed"}]
    with pytest.raises(ValueError, match="series"):
        write_bundle(report, tmp_path, [], bad)
    assert not any(tmp_path.iterdir())
    bad[0]["status"] = ""
    with pytest.raises(ValueError, match="series"):
        write_bundle(report, tmp_path, [], bad)


def test_report_records_evaluated_poses_interpretation_and_force_frame():
    run = run_pipeline(parse_case(sweep_raw(GRID | {"vary": {"PIP_flex": {"start": 0, "stop": 10, "step": 5, "unit": "deg"}}})),
                       PlanarFinger())
    rep = build_report(run, run_id="r1", started_utc="a", finished_utc="b", model_identity={}, environment={})
    ps = rep["pose_set"]
    assert ps["interpretation"] == "independent_grid"
    assert [p["id"] for p in ps["evaluated_poses"]] == ["ref", "grid-0001", "grid-0002", "grid-0003"]
    assert [p["origin"] for p in ps["evaluated_poses"]] == ["explicit", "expanded", "expanded", "expanded"]
    assert ps["evaluated_poses"][2]["source_values"]["PIP_flex"] == 5.0
    assert ps["evaluated_poses"][2]["unit"] == "deg" and ps["evaluated_poses"][2]["time_s"] is None
    assert ps["pose_range"]["mode"] == "independent_grid"
    assert rep["load"]["force_frame"] == "ground"
    assert rep["summaries"][0]["candidate_id"] == "planar-1"
    assert rep["summaries"][0]["source"] == "synthetic_fixture"
    plain = build_report(run_pipeline(parse_case(raw_analytic()), PlanarFinger()), run_id="r2",
                         started_utc="a", finished_utc="b", model_identity={}, environment={})
    assert plain["pose_set"]["interpretation"] == "explicit"
    assert [p["id"] for p in plain["pose_set"]["evaluated_poses"]] == ["ref"]


def test_cli_analytic_sweep_writes_series_csv(tmp_path, capsys):
    import csv
    from griplab import cli

    case = tmp_path / "sweep.json"
    case.write_text(json.dumps(sweep_raw(GRID | {"vary": {"PIP_flex": {"start": 0, "stop": 20, "step": 10, "unit": "deg"}}})))
    assert cli.main(["run", str(case), "--out", str(tmp_path / "out"), "--backend", "analytic"]) == 0
    (bundle,) = [p for p in (tmp_path / "out").iterdir() if not p.name.startswith(".")]
    assert (bundle / "COMPLETE.json").is_file()
    with open(bundle / "series.csv", newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert [r["pose_id"] for r in rows] == ["ref", "grid-0001", "grid-0002", "grid-0003"]
    assert all(r["force_N"] and r["status"] == "ok" and r["source"] == "synthetic_fixture" for r in rows)
    out = capsys.readouterr().out
    assert "4 pose(s)" in out
    assert "summary" in out and "synthetic_fixture" in out


def _summary_line(tmp_path, capsys, raw):
    from griplab import cli

    case = tmp_path / "c.json"
    case.write_text(json.dumps(raw))
    cli.main(["run", str(case), "--out", str(tmp_path / "out"), "--backend", "analytic"])
    return [ln for ln in capsys.readouterr().out.splitlines() if ln.startswith("summary ")]


def test_cli_summary_says_unknown_not_no_push_when_no_force_was_solved(tmp_path, capsys):  # CP4 M2
    raw = sweep_raw(GRID | {"vary": {"PIP_flex": {"start": 0, "stop": 10, "step": 5, "unit": "deg"}}})
    raw["load"] = None  # no load: the demand and so every force is unknown
    (line,) = _summary_line(tmp_path, capsys, raw)
    assert "max push unknown, max pull unknown" in line
    assert "no push" not in line and "no pull" not in line


def test_cli_summary_keeps_no_push_no_pull_for_a_real_zero(tmp_path, capsys):  # CP4 M2
    raw = sweep_raw(GRID | {"vary": {"PIP_flex": {"start": 0, "stop": 10, "step": 5, "unit": "deg"}}})
    raw["load"]["force"] = [0.0, 0.0, 0.0]  # a solved force of exactly 0 is "no push / no pull"
    (line,) = _summary_line(tmp_path, capsys, raw)
    assert "max push no push, max pull no pull" in line


def test_cli_summary_says_failures_are_for_this_candidate(tmp_path, capsys):  # CP4 M3
    raw = sweep_raw(GRID | {"vary": {"PIP_flex": {"start": 0, "stop": 10, "step": 5, "unit": "deg"}}})
    make_endpoints_coincident(raw)  # a candidate error at every pose
    (line,) = _summary_line(tmp_path, capsys, raw)
    assert "4 poses, 4 failed for this candidate;" in line
    assert "4 poses, 4 failed;" not in line


# ------------------------------------------------------------------ real model


def test_sweep_cases_expand_to_twenty_poses():
    # No OpenSim and no model file: load_case only parses (model.path is null), so CI checks the
    # two committed sweep case files too.
    for name in ("first_case_pip_sweep.json", "first_case_pip_sweep_bodyload.json"):
        case = load_case(REPO / "cases" / name)
        assert len(case.poses) == 20 and case.poses[0].id == "ref" and case.poses[-1].id == "grid-0019"
        assert case.poses[-1].source_values["PIP_flex"] == 90.0
        assert case.poses[-1].source_values["MCP2_flex"] == 30.0  # copied from the base


def test_body_frame_sweep_declares_no_reference():
    # Its load is in a body frame, so it can never match the ground-frame reference. Declaring
    # model.reference_sha256 would only put "(reference declared but not compared)" on every run.
    body = load_case(REPO / "cases" / "first_case_pip_sweep_bodyload.json")
    assert body.load.force_frame != "ground" and body.model.reference_sha256 is None
    ground = load_case(REPO / "cases" / "first_case_pip_sweep.json")
    assert ground.load.force_frame == "ground" and ground.model.reference_sha256 is not None


@pytest.mark.opensim
def test_real_model_pip_dorsal_flips_between_60_and_90(tmp_path, model_path, fresh_backend):
    case = load_case(REPO / "cases" / "first_case_pip_sweep.json")
    assert case.load.force_frame == "ground"
    run = run_pipeline(case, fresh_backend)
    assert run.execution.value == "completed" and not run.partial
    (s,) = run.summaries
    assert s.n_poses == 20 and s.n_failed == 0
    assert len(s.direction_changes) == 1
    flip_pose = next(p for p in case.poses if p.id == s.direction_changes[0])
    flip_pip = flip_pose.source_values["PIP_flex"]
    assert 65.0 <= flip_pip <= 90.0, (s.direction_changes, flip_pip)
    assert any(r is Reason.FORCE_DIRECTION_CHANGE for r, _ in s.warnings)
    assert s.source is Source.SYNTHETIC_FIXTURE  # synthetic mount and hardware, never "computed"
    # the explicit ref pose and the grid pose at 45 deg are reference-checked and pass
    checks = [p.reference_check for p in run.poses if p.reference_check is not None]
    assert len(checks) == 2 and all(c.outcome is Outcome.PASS for c in checks)


@pytest.mark.opensim
def test_body_frame_sweep_differs_from_ground_sweep(tmp_path, model_path, lm):
    from model_helpers import backend_for, model_copy

    def pip_torques(case_name):
        case = load_case(REPO / "cases" / case_name)
        run = run_pipeline(case, backend_for(lm, model_copy(lm)))
        assert not run.partial
        i = case.scope.demand_coordinates.index("PIP_flex")
        taus = [p.demand.holding_Nm[i] for p in run.poses if p.pose_id.startswith("grid")]
        rep = build_report(run, run_id="r", started_utc="a", finished_utc="b", model_identity={},
                           environment={}, reference=resolve_reference(case))
        return taus, rep["load"]["force_frame"], run

    body, body_frame, body_run = pip_torques("first_case_pip_sweep_bodyload.json")
    ground, ground_frame, _ = pip_torques("first_case_pip_sweep.json")
    assert body_frame == "Iphalanx3" and ground_frame == "ground"
    assert len(body) == len(ground) == 19
    assert max(body) - min(body) <= 1e-9
    assert body[0] == pytest.approx(0.054463, abs=1e-6)
    assert max(ground) - min(ground) > 0.01
    assert min(ground) == pytest.approx(0.0318, abs=1e-3) and max(ground) == pytest.approx(0.0550, abs=1e-3)
    # the body-frame load never matches the ground-frame reference
    assert all(p.reference_check is None for p in body_run.poses)
    assert body_run.reference_uncompared is None  # no reference declared, so nothing to flag


# ---- series.csv rows for results that lack what they should carry: labelled, never an exception ----
# series_rows runs outside the pipeline's post-processing guard, so a missing part is a null with a
# reason in the row's status, not a raise.


def _small_run(solver="single"):
    raw = sweep_raw(GRID | {"vary": {"PIP_flex": {"start": 0, "stop": 10, "step": 10, "unit": "deg"}}})
    raw["scope"]["solver"] = solver
    return run_pipeline(parse_case(raw), PlanarFinger())


def test_unsolved_reason_of_a_result_with_no_error_and_no_solution_reason_is_missing_field():
    from griplab.core.sweep import _unsolved_reason
    assert _unsolved_reason(failed("a", Reason.LOAD_UNKNOWN)) is Reason.LOAD_UNKNOWN
    assert _unsolved_reason(CandidateResult("c", "a")) is Reason.MISSING_FIELD


def test_series_row_of_a_pose_with_no_candidate_result_is_missing_field():
    run = _small_run()
    run.poses[0].candidates = []
    rows = series_rows(run)
    assert rows[0]["status"] == Reason.MISSING_FIELD.value
    assert rows[0]["force_N"] == "" and rows[0]["length_m"] == ""
    assert rows[1]["status"] == "ok"


def test_coupled_series_row_without_a_solution_is_missing_field():
    run = _small_run("coupled")
    run.poses[0].coupled = None
    rows = series_rows(run)
    assert rows[0]["status"] == Reason.MISSING_FIELD.value and rows[0]["force_N"] == ""
    assert rows[1]["status"] != Reason.MISSING_FIELD.value


def test_coupled_series_row_of_an_unsolved_set_with_no_diagnostics_is_not_modelled():
    import dataclasses
    run = _small_run("coupled")
    sol = run.poses[0].coupled
    run.poses[0].coupled = dataclasses.replace(
        sol, forces_N=(None,) * len(sol.forces_N), diagnostics=()
    )
    rows = series_rows(run)
    assert rows[0]["status"] == Reason.NOT_MODELLED.value and rows[0]["force_N"] == ""
