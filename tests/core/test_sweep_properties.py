"""Properties of sweeps, the stroke and speed checks and candidate ranking (Hypothesis).

Sweeps run through the whole pipeline on the analytic `PlanarFinger`; no OpenSim and no model.
"""

import itertools
import math

import pytest

from griplab import REPO_ROOT
from griplab.core.analytic import PlanarFinger
from griplab.core.case import Hardware, parse_case, strict_json_loads
from griplab.core.compare import compare_candidates
from griplab.core.feasibility import check_stroke
from griplab.core.states import Feasibility, Outcome, Reason
from griplab.core.sweep import CandidateSummary
from griplab.pipeline import run_pipeline

hypothesis = pytest.importorskip("hypothesis")
given, st = hypothesis.given, hypothesis.strategies

FIXTURE = (REPO_ROOT / "tests" / "fixtures" / "analytic_case.json").read_text(encoding="utf-8")
COORDS = ("MCP2_flex", "PIP_flex", "DIP_flex")


# ------------------------------------------------------------------ AC-1: ranking

magnitudes = st.sampled_from([0.0, 1.0, 2.0]) | st.floats(0.0, 1e6)
optional_magnitudes = st.none() | magnitudes


@st.composite
def summary_sets(draw):
    summaries = []
    for i in range(draw(st.integers(0, 8))):
        feasibility = draw(st.sampled_from(Feasibility))
        push, pull = draw(optional_magnitudes), draw(optional_magnitudes)
        solved = draw(st.integers(1 if push is not None or pull is not None else 0, 3))
        reasons = ()
        if feasibility is Feasibility.INFEASIBLE:
            reasons = tuple(draw(st.lists(st.sampled_from(Reason), min_size=1, max_size=3)))
        summaries.append(
            CandidateSummary(
                candidate_id=f"c{i}", n_poses=3, n_failed=0, max_push_N=push, max_pull_N=pull,
                min_length_m=None, max_length_m=None, stroke_m=draw(optional_magnitudes),
                worst_residual_Nm=None, worst_residual_pose=None, direction_changes=(),
                max_length_rate_m_per_s=None, speed_reason=Reason.NOT_TIMED, checks=(), warnings=(),
                feasibility=feasibility, sampling_note="", reasons=reasons, n_solved=solved,
            )
        )
    return summaries


def _independent_peak(summary: CandidateSummary) -> float | None:
    """Derive peak force directly from summary fields without calling production peak_force_N."""
    if summary.max_push_N is None and summary.max_pull_N is None:
        return 0.0 if summary.n_solved > 0 else None
    return max(
        0.0 if summary.max_push_N is None else summary.max_push_N,
        0.0 if summary.max_pull_N is None else summary.max_pull_N,
    )


@given(summary_sets())
def test_ac_1_only_feasible_candidates_with_a_known_peak_are_ranked_best_first(summaries):
    result = compare_candidates(summaries)
    by_id = {s.candidate_id: s for s in summaries}
    peaks = {s.candidate_id: _independent_peak(s) for s in summaries}
    known = {
        s.candidate_id for s in summaries
        if s.feasibility is Feasibility.FEASIBLE and peaks[s.candidate_id] is not None
    }
    expected_ineligible = {
        s.candidate_id: tuple(dict.fromkeys(s.reasons))
        for s in summaries
        if s.feasibility is Feasibility.INFEASIBLE
    }

    assert sorted(result.ranked) == sorted(known)
    assert result.ineligible == expected_ineligible
    assert sorted(result.unassessed) == sorted(set(by_id) - known - set(expected_ineligible))
    for better, worse in itertools.pairwise(by_id[cid] for cid in result.ranked):
        better_peak, worse_peak = peaks[better.candidate_id], peaks[worse.candidate_id]
        assert better_peak is not None and worse_peak is not None
        assert better_peak <= worse_peak
        if better_peak == worse_peak and worse.stroke_m is not None:
            assert better.stroke_m is not None
            assert better.stroke_m <= worse.stroke_m


# ------------------------------------------------------------------ AC-2: stroke

lengths = st.floats(0.0, 10.0)
stroke_limits = st.none() | st.floats(0.0, 20.0)


def stroke_check(values, limit):
    hw = Hardware("hw", None, None, None, None, limit, None, "synthetic_test_only")
    return check_stroke(values, hw, unknown_reason=Reason.NOT_MODELLED)


@given(st.lists(lengths, min_size=2, max_size=8), stroke_limits, st.data())
def test_ac_2_stroke_is_never_negative_and_ignores_pose_order(values, limit, data):
    first = stroke_check(values, limit)
    second = stroke_check(data.draw(st.permutations(values)), limit)
    expected_stroke = max(values) - min(values)
    assert first.value >= 0
    assert first.value == pytest.approx(expected_stroke, abs=1e-12)
    assert (second.outcome, second.value) == (first.outcome, first.value)
    if limit is None:
        assert first.outcome is Outcome.UNASSESSED
    elif expected_stroke <= limit + 1e-12:
        assert first.outcome is Outcome.PASS
    else:
        assert first.outcome is Outcome.FAIL


@given(st.lists(st.none() | lengths, min_size=1, max_size=7), stroke_limits, st.data())
def test_ac_2_an_unknown_length_leaves_the_stroke_unassessed(values, limit, data):
    with_unknown = data.draw(st.permutations([*values, None]))
    check = stroke_check(with_unknown, limit)
    assert (check.outcome, check.value, check.reason) == (Outcome.UNASSESSED, None, Reason.NOT_MODELLED)


# ------------------------------------------------------------------ sweeps

angles_deg = st.floats(0.0, 80.0)


@st.composite
def sweeps(draw):
    """A case dict with one explicit base pose and a coordinated path from it."""
    case = strict_json_loads(FIXTURE)
    case["poses"][0]["values"] = {name: draw(angles_deg) for name in COORDS}
    varied = draw(st.lists(st.sampled_from(COORDS), min_size=1, max_size=3, unique=True))
    case["pose_range"] = {
        "base": "ref",
        "mode": "coordinated",
        "samples": draw(st.integers(2, 5)),
        "vary": {name: {"start": draw(angles_deg), "stop": draw(angles_deg), "unit": "deg"} for name in varied},
    }
    return case


def run(case_dict):
    result = run_pipeline(parse_case(case_dict), PlanarFinger())
    assert result.n_failed_poses == 0
    assert not result.post_processing
    return result


def speed_check(result):
    (check,) = [c for c in result.summaries[0].checks if c.name == "speed"]
    return check


def path_rate(result, duration_s):
    """Largest |dL|/dt (m/s) from the mount's endpoints at the path poses (not the explicit one)."""
    finger = PlanarFinger()
    mount = result.case.candidates[0]
    path_lengths = []
    for pose in result.case.poses[1:]:
        finger.set_pose(pose.values_rad)
        ends = [finger.point_in_ground(end.body, end.point_local_m) for end in (mount.a, mount.b)]
        path_lengths.append(math.dist(*ends))
    dt = duration_s / (len(path_lengths) - 1)
    return max(abs(b - a) for a, b in itertools.pairwise(path_lengths)) / dt


# ------------------------------------------------------------------ AC-3: speed


@given(sweeps(), st.none() | st.floats(0.0, 10.0))
def test_ac_3_an_untimed_sweep_never_judges_speed(case, rating):
    case["hardware"].update(speed=rating, speed_unit="m/s")
    check = speed_check(run(case))
    assert (check.outcome, check.value, check.reason) == (Outcome.NOT_APPLICABLE, None, Reason.NOT_TIMED)


@given(sweeps(), st.floats(0.1, 100.0), st.floats(0.0, 0.5) | st.floats(2.0, 4.0))
def test_ac_3_a_rated_timed_sweep_passes_or_fails_on_the_fastest_step(case, duration_s, factor):
    case["pose_range"]["duration_s"] = duration_s
    rate = path_rate(run(case), duration_s)
    # A rate within rounding of zero is inside the check's slack whatever the rating is.
    hypothesis.assume(rate < 1e-13 or rate > 1e-9)
    case["hardware"].update(speed=factor * rate, speed_unit="m/s")
    check = speed_check(run(case))
    assert check.value == pytest.approx(rate, rel=1e-9, abs=1e-12)
    assert check.outcome is (Outcome.FAIL if factor < 1 and rate > 1e-9 else Outcome.PASS)


@given(sweeps(), st.floats(0.1, 100.0))
def test_ac_3_an_unrated_speed_on_a_timed_sweep_is_unassessed(case, duration_s):
    case["pose_range"]["duration_s"] = duration_s
    case["hardware"]["speed"] = None
    result = run(case)
    check = speed_check(result)
    assert (check.outcome, check.reason) == (Outcome.UNASSESSED, Reason.LIMIT_UNKNOWN)
    assert check.value == pytest.approx(path_rate(result, duration_s), rel=1e-9, abs=1e-12)


def test_ac_3_rated_speed_exactly_at_limit_passes_and_just_below_fails():
    case = strict_json_loads(FIXTURE)
    case["pose_range"] = {
        "base": "ref",
        "mode": "coordinated",
        "samples": 5,
        "duration_s": 2.0,
        "vary": {"PIP_flex": {"start": 0.0, "stop": 60.0, "unit": "deg"}},
    }
    rate = path_rate(run(case), 2.0)
    assert rate > 1e-4

    case["hardware"].update(speed=rate, speed_unit="m/s")
    at_limit = speed_check(run(case))
    assert at_limit.outcome is Outcome.PASS

    case["hardware"].update(speed=rate - 1e-6, speed_unit="m/s")
    below_limit = speed_check(run(case))
    assert below_limit.outcome is Outcome.FAIL


# ------------------------------------------------------------------ AC-4: load scaling

load_forces = st.lists(st.floats(-50.0, 50.0), min_size=3, max_size=3)


@given(sweeps(), load_forces, st.sampled_from(["ground", "Iphalanx3"]), st.floats(0.05, 20.0))
def test_ac_4_scaling_the_load_scales_every_force_and_keeps_the_stroke(case, force, frame, k):
    case["hardware"] = None  # no ratings: nothing limits or clamps a force
    case["load"].update(force=force, force_frame=frame)
    base = run(case)
    case["load"]["force"] = [k * f for f in force]
    scaled = run(case)
    # A demand under the residual tolerance is solved as zero force, so scaling must not cross it.
    tolerance = base.case.tolerances.residual_Nm
    hypothesis.assume(
        all(
            abs(tau) * max(1.0, k) < tolerance / 10 or abs(tau) * min(1.0, k) > 10 * tolerance
            for p in base.poses
            for tau in p.demand.assistance_Nm
        )
    )

    for before, after in zip(base.poses, scaled.poses, strict=True):
        one, many = before.candidates[0].solution, after.candidates[0].solution
        assert many.direction == one.direction
        if one.force_N is None:  # no leverage at this pose, whatever the load
            assert many.force_N is None
        else:
            assert many.force_N == pytest.approx(k * one.force_N, rel=1e-9)
    (one,), (many,) = base.summaries, scaled.summaries
    for name in ("max_push_N", "max_pull_N"):
        peak = getattr(one, name)
        assert getattr(many, name) == (None if peak is None else pytest.approx(k * peak, rel=1e-9))
    assert many.stroke_m == one.stroke_m
