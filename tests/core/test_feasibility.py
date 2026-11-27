from dataclasses import replace

import pytest

from griplab.core.feasibility import (
    UNMODELLED,
    check_direction,
    check_force_limit,
    check_length_range,
    check_residual,
    check_speed,
    without_hardware,
    check_stroke,
    overall_feasibility,
    unmodelled_checks,
)
from griplab.core.case import Tolerances
from griplab.core.solver1d import solve_single_joint
from griplab.core.states import Check, Feasibility, GripLabError, Outcome, Reason
from fixtures.seeds import SYN

NAN = float("nan")
INF = float("inf")
# Every check now needs the upstream cause of an unknown value, passed explicitly.
UNK = Reason.ASSISTANCE_UNRESOLVED
MISSING = Reason.MISSING_FIELD


# ---- brief tests -------------------------------------------------------------------------


def test_synthetic_limits():
    assert check_force_limit(-3.5, SYN, unknown_reason=UNK).outcome is Outcome.PASS
    assert check_force_limit(25.0, SYN, unknown_reason=UNK).reason is Reason.FORCE_LIMIT_EXCEEDED
    assert check_length_range(0.04, SYN, unknown_reason=MISSING).outcome is Outcome.PASS
    assert check_length_range(0.08, SYN, unknown_reason=MISSING).outcome is Outcome.FAIL
    assert check_stroke([0.04], SYN, unknown_reason=MISSING).outcome is Outcome.NOT_APPLICABLE
    assert check_stroke([0.03, 0.09], SYN, unknown_reason=MISSING).reason is Reason.STROKE_EXCEEDED


def test_unknown_limit_is_unassessed_never_pass():
    c = check_force_limit(1.0, replace(SYN, max_push_N=None), unknown_reason=UNK)
    assert c.outcome is Outcome.UNASSESSED


def test_one_failing_residual_blocks_feasibility():  # G7.2
    f, r = overall_feasibility(
        [
            Check("force_limit", Outcome.PASS),
            check_residual("PIP_flex", 1e-3, 1e-6, unknown_reason=UNK),
        ]
    )
    assert f is Feasibility.INFEASIBLE and Reason.RESIDUAL_EXCEEDS_TOLERANCE in r


def test_unmodelled_listed_but_do_not_block_modelled_feasibility():
    f, _ = overall_feasibility([Check("force_limit", Outcome.PASS), *unmodelled_checks()])
    assert f is Feasibility.FEASIBLE
    assert {c.name for c in unmodelled_checks()} == set(UNMODELLED)


# ---- force limit -------------------------------------------------------------------------


def test_force_limit_populates_every_field_on_push():
    c = check_force_limit(5.0, SYN, unknown_reason=UNK)
    assert c.name == "force_limit" and c.outcome is Outcome.PASS
    assert c.value == 5.0 and c.threshold == 20.0 and c.unit == "N"
    assert c.reason is None and c.message
    assert type(c.value) is float and type(c.threshold) is float


def test_force_limit_pull_uses_magnitude_against_max_pull():
    hw = replace(SYN, max_push_N=100.0, max_pull_N=4.0)
    ok = check_force_limit(-4.0, hw, unknown_reason=UNK)
    assert ok.outcome is Outcome.PASS and ok.threshold == 4.0 and ok.value == -4.0
    bad = check_force_limit(-4.5, hw, unknown_reason=UNK)
    assert bad.outcome is Outcome.FAIL and bad.reason is Reason.FORCE_LIMIT_EXCEEDED
    assert bad.threshold == 4.0 and bad.value == -4.5


def test_force_limit_push_does_not_use_pull_rating():
    hw = replace(SYN, max_push_N=4.0, max_pull_N=100.0)
    assert check_force_limit(4.5, hw, unknown_reason=UNK).outcome is Outcome.FAIL


def test_force_limit_inclusive_boundary_is_pass():
    assert check_force_limit(20.0, SYN, unknown_reason=UNK).outcome is Outcome.PASS
    assert check_force_limit(-20.0, SYN, unknown_reason=UNK).outcome is Outcome.PASS
    assert check_force_limit(20.000001, SYN, unknown_reason=UNK).outcome is Outcome.FAIL
    assert check_force_limit(-20.000001, SYN, unknown_reason=UNK).outcome is Outcome.FAIL


def test_force_limit_zero_passes():
    c = check_force_limit(0.0, SYN, unknown_reason=UNK)
    assert c.outcome is Outcome.PASS and c.value == 0.0


def test_force_limit_zero_passes_even_with_no_hardware():
    # No force is required, so no rating can be exceeded.
    assert check_force_limit(0.0, None, unknown_reason=UNK).outcome is Outcome.PASS
    no_ratings = replace(SYN, max_push_N=None, max_pull_N=None)
    assert check_force_limit(-0.0, no_ratings, unknown_reason=UNK).outcome is Outcome.PASS


def test_force_limit_none_force_is_unassessed():
    c = check_force_limit(None, SYN, unknown_reason=UNK)
    assert c.outcome is Outcome.UNASSESSED and c.value is None and c.unit == "N"
    assert c.message


def test_force_limit_no_hardware_is_unassessed_limit_unknown():
    c = check_force_limit(3.0, None, unknown_reason=UNK)
    assert c.outcome is Outcome.UNASSESSED and c.reason is Reason.LIMIT_UNKNOWN
    assert c.value == 3.0 and c.threshold is None


def test_force_limit_unknown_push_rating_only_affects_push():
    hw = replace(SYN, max_push_N=None)
    push = check_force_limit(1.0, hw, unknown_reason=UNK)
    assert push.outcome is Outcome.UNASSESSED and push.reason is Reason.LIMIT_UNKNOWN
    assert push.threshold is None and push.value == 1.0
    assert check_force_limit(-1.0, hw, unknown_reason=UNK).outcome is Outcome.PASS


def test_force_limit_unknown_pull_rating_only_affects_pull():
    hw = replace(SYN, max_pull_N=None)
    pull = check_force_limit(-1.0, hw, unknown_reason=UNK)
    assert pull.outcome is Outcome.UNASSESSED and pull.reason is Reason.LIMIT_UNKNOWN
    assert pull.threshold is None and pull.value == -1.0
    assert check_force_limit(1.0, hw, unknown_reason=UNK).outcome is Outcome.PASS


@pytest.mark.parametrize("bad", [NAN, INF, -INF])
def test_force_limit_non_finite_force_raises(bad):
    with pytest.raises(GripLabError) as e:
        check_force_limit(bad, SYN, unknown_reason=UNK)
    assert e.value.reason is Reason.NON_FINITE


# ---- length range ------------------------------------------------------------------------


def test_length_range_fields_and_inclusive_bounds():
    c = check_length_range(0.04, SYN, unknown_reason=MISSING)
    assert c.name == "length_range" and c.outcome is Outcome.PASS
    assert c.value == 0.04 and c.unit == "m" and c.message and c.reason is None
    assert c.threshold in (0.020, 0.070)
    assert check_length_range(0.020, SYN, unknown_reason=MISSING).outcome is Outcome.PASS
    assert check_length_range(0.070, SYN, unknown_reason=MISSING).outcome is Outcome.PASS


def test_length_range_below_min_fails_with_min_threshold():
    c = check_length_range(0.019, SYN, unknown_reason=MISSING)
    assert c.outcome is Outcome.FAIL and c.reason is Reason.LENGTH_OUT_OF_RANGE
    assert c.threshold == 0.020 and c.value == 0.019


def test_length_range_above_max_fails_with_max_threshold():
    c = check_length_range(0.08, SYN, unknown_reason=MISSING)
    assert c.outcome is Outcome.FAIL and c.reason is Reason.LENGTH_OUT_OF_RANGE
    assert c.threshold == 0.070


def test_length_range_none_value_is_unassessed_with_missing_field():
    c = check_length_range(None, SYN, unknown_reason=MISSING)
    assert c.outcome is Outcome.UNASSESSED and c.reason is Reason.MISSING_FIELD
    assert c.value is None and c.message == "length unknown" and c.unit == "m"


def test_length_range_no_hardware_is_unassessed_limit_unknown():
    c = check_length_range(0.04, None, unknown_reason=MISSING)
    assert c.outcome is Outcome.UNASSESSED and c.reason is Reason.LIMIT_UNKNOWN
    assert c.threshold is None


def test_length_range_both_bounds_unknown():
    hw = replace(SYN, min_length_m=None, max_length_m=None)
    c = check_length_range(0.04, hw, unknown_reason=MISSING)
    assert c.outcome is Outcome.UNASSESSED and c.reason is Reason.LIMIT_UNKNOWN


def test_length_range_only_min_known():
    hw = replace(SYN, max_length_m=None)
    below = check_length_range(0.01, hw, unknown_reason=MISSING)
    assert below.outcome is Outcome.FAIL and below.reason is Reason.LENGTH_OUT_OF_RANGE
    assert below.threshold == 0.020
    # the unknown max could still be violated
    inside = check_length_range(0.5, hw, unknown_reason=MISSING)
    assert inside.outcome is Outcome.UNASSESSED and inside.reason is Reason.LIMIT_UNKNOWN
    assert inside.threshold == 0.020 and inside.value == 0.5


def test_length_range_only_max_known():
    hw = replace(SYN, min_length_m=None)
    above = check_length_range(0.08, hw, unknown_reason=MISSING)
    assert above.outcome is Outcome.FAIL and above.reason is Reason.LENGTH_OUT_OF_RANGE
    assert above.threshold == 0.070
    inside = check_length_range(0.001, hw, unknown_reason=MISSING)
    assert inside.outcome is Outcome.UNASSESSED and inside.reason is Reason.LIMIT_UNKNOWN
    assert inside.threshold == 0.070


@pytest.mark.parametrize("bad", [NAN, INF])
def test_length_range_non_finite_raises(bad):
    with pytest.raises(GripLabError) as e:
        check_length_range(bad, SYN, unknown_reason=MISSING)
    assert e.value.reason is Reason.NON_FINITE


# ---- stroke ------------------------------------------------------------------------------


def test_stroke_value_is_max_minus_min_and_passes_inclusive():
    c = check_stroke([0.02, 0.045, 0.07], SYN, unknown_reason=MISSING)
    assert c.name == "stroke" and c.outcome is Outcome.PASS
    assert c.value == pytest.approx(0.05) and c.threshold == 0.050 and c.unit == "m"
    assert c.reason is None and c.message
    assert check_stroke([0.03, 0.05], SYN, unknown_reason=MISSING).outcome is Outcome.PASS


def test_stroke_float_noise_at_the_limit_still_passes():
    hw = replace(SYN, stroke_m=0.06)
    assert 0.07 - 0.01 > 0.06  # the subtraction really does overshoot in floating point
    assert check_stroke([0.01, 0.07], hw, unknown_reason=MISSING).outcome is Outcome.PASS
    assert check_stroke([0.01, 0.07 + 1e-9], hw, unknown_reason=MISSING).outcome is Outcome.FAIL


def test_stroke_exceeded_fails():
    c = check_stroke([0.03, 0.09], SYN, unknown_reason=MISSING)
    assert c.outcome is Outcome.FAIL and c.reason is Reason.STROKE_EXCEEDED
    assert c.value == pytest.approx(0.06)


def test_stroke_fewer_than_two_lengths_is_not_applicable():
    for lengths in ([], [0.04]):
        c = check_stroke(lengths, SYN, unknown_reason=MISSING)
        assert c.outcome is Outcome.NOT_APPLICABLE and c.reason is Reason.SINGLE_POSE
        assert c.unit == "m" and c.message


def test_stroke_unknown_rating_is_unassessed_limit_unknown():
    c = check_stroke([0.03, 0.09], replace(SYN, stroke_m=None), unknown_reason=MISSING)
    assert c.outcome is Outcome.UNASSESSED and c.reason is Reason.LIMIT_UNKNOWN
    assert c.value == pytest.approx(0.06) and c.threshold is None


def test_stroke_no_hardware_is_unassessed_limit_unknown():
    c = check_stroke([0.03, 0.04], None, unknown_reason=MISSING)
    assert c.outcome is Outcome.UNASSESSED and c.reason is Reason.LIMIT_UNKNOWN


def test_stroke_unknown_length_is_unassessed_and_named():
    c = check_stroke([0.03, None, 0.04], SYN, unknown_reason=MISSING)
    assert c.outcome is Outcome.UNASSESSED and c.value is None
    assert "1" in c.message and "unknown" in c.message


def test_stroke_unknown_length_never_dropped_even_if_known_ones_exceed():
    c = check_stroke([0.0, None, 1.0], SYN, unknown_reason=MISSING)
    assert c.outcome is Outcome.UNASSESSED


def test_stroke_single_known_with_unknown_is_unassessed_not_single_pose():
    assert check_stroke([0.03, None], SYN, unknown_reason=MISSING).outcome is Outcome.UNASSESSED


@pytest.mark.parametrize("bad", [NAN, INF])
def test_stroke_non_finite_raises(bad):
    with pytest.raises(GripLabError) as e:
        check_stroke([0.03, bad], SYN, unknown_reason=MISSING)
    assert e.value.reason is Reason.NON_FINITE


# ---- residual ----------------------------------------------------------------------------


def test_residual_pass_inclusive_and_fail():
    c = check_residual("PIP_flex", 1e-7, 1e-6, unknown_reason=UNK)
    assert c.name == "residual:PIP_flex" and c.outcome is Outcome.PASS
    assert c.value == 1e-7 and c.threshold == 1e-6 and c.unit == "N·m" and c.message
    assert check_residual("PIP_flex", -1e-6, 1e-6, unknown_reason=UNK).outcome is Outcome.PASS
    bad = check_residual("PIP_flex", -2e-6, 1e-6, unknown_reason=UNK)
    assert bad.outcome is Outcome.FAIL and bad.reason is Reason.RESIDUAL_EXCEEDS_TOLERANCE
    assert bad.value == -2e-6 and bad.threshold == 1e-6


def test_residual_none_is_unassessed():
    c = check_residual("DIP_flex", None, 1e-6, unknown_reason=UNK)
    assert c.name == "residual:DIP_flex" and c.outcome is Outcome.UNASSESSED
    assert c.value is None and c.threshold == 1e-6 and c.unit == "N·m"


@pytest.mark.parametrize("bad", [NAN, INF])
def test_residual_non_finite_raises(bad):
    with pytest.raises(GripLabError) as e:
        check_residual("PIP_flex", bad, 1e-6, unknown_reason=UNK)
    assert e.value.reason is Reason.NON_FINITE
    with pytest.raises(GripLabError) as e:
        check_residual("PIP_flex", 0.0, bad, unknown_reason=UNK)
    assert e.value.reason is Reason.NON_FINITE


# ---- direction ---------------------------------------------------------------------------

T = Tolerances()


def _sol(tau, R, allowed):
    return solve_single_joint(tau, R, allowed, T, "PIP_flex", "ideal")


def test_direction_allowed_passes():
    c = check_direction(_sol(0.035, -0.010, "both"))
    assert c.name == "direction" and c.outcome is Outcome.PASS and c.reason is None
    assert c.value == pytest.approx(-3.5) and c.unit == "N" and c.message


def test_direction_zero_force_passes():
    c = check_direction(_sol(0.0, -0.010, "push"))
    assert c.outcome is Outcome.PASS and c.value == 0.0


def test_direction_not_allowed_fails_with_unclamped_value():
    c = check_direction(_sol(0.035, -0.010, "push"))
    assert c.outcome is Outcome.FAIL and c.reason is Reason.DIRECTION_NOT_ALLOWED
    assert c.value == pytest.approx(-3.5)


def test_direction_unknown_is_unassessed_and_passes_solver_reason_through():
    c = check_direction(_sol(None, -0.010, "both"))
    assert c.outcome is Outcome.UNASSESSED and c.reason is Reason.ASSISTANCE_UNRESOLVED
    assert c.value is None


def test_direction_zero_leverage_fails_and_keeps_its_cause():
    # The actuator cannot supply the demanded torque at all: a failure, not an unknown.
    z = check_direction(_sol(0.035, 0.0, "both"))
    assert z.outcome is Outcome.FAIL and z.reason is Reason.ZERO_LEVERAGE
    assert z.value is None and z.message


# ---- unmodelled and overall --------------------------------------------------------------


def test_unmodelled_checks_all_unassessed_not_modelled():
    cs = unmodelled_checks()
    assert [c.name for c in cs] == list(UNMODELLED)
    assert all(c.outcome is Outcome.UNASSESSED and c.reason is Reason.NOT_MODELLED for c in cs)
    assert all(c.message for c in cs)
    assert UNMODELLED == (
        "collision", "clearance", "buckling", "bracket_strap_loads", "skin_pressure", "comfort",
    )


def test_overall_any_fail_is_infeasible_with_fail_reasons_only():
    checks = [
        Check("a", Outcome.FAIL, reason=Reason.FORCE_LIMIT_EXCEEDED),
        Check("b", Outcome.UNASSESSED, reason=Reason.LIMIT_UNKNOWN),
        Check("c", Outcome.FAIL, reason=Reason.STROKE_EXCEEDED),
        Check("d", Outcome.FAIL, reason=Reason.FORCE_LIMIT_EXCEEDED),
    ]
    f, r = overall_feasibility(checks)
    assert f is Feasibility.INFEASIBLE
    assert r == (Reason.FORCE_LIMIT_EXCEEDED, Reason.STROKE_EXCEEDED)


def test_overall_unassessed_without_fail_carries_reasons():
    checks = [
        Check("a", Outcome.PASS),
        Check("b", Outcome.UNASSESSED, reason=Reason.LIMIT_UNKNOWN),
        Check("c", Outcome.UNASSESSED),
    ]
    f, r = overall_feasibility(checks)
    assert f is Feasibility.UNASSESSED and r == (Reason.LIMIT_UNKNOWN,)


def test_overall_feasible_has_no_reasons_and_ignores_not_applicable():
    f, r = overall_feasibility(
        [
            Check("a", Outcome.PASS),
            Check("stroke", Outcome.NOT_APPLICABLE, reason=Reason.SINGLE_POSE),
        ]
    )
    assert f is Feasibility.FEASIBLE and r == ()


def test_overall_ignores_unmodelled_names_even_if_they_fail():
    f, r = overall_feasibility(
        [Check("a", Outcome.PASS), Check("collision", Outcome.FAIL, reason=Reason.NOT_MODELLED)]
    )
    assert f is Feasibility.FEASIBLE and r == ()


def test_overall_with_no_modelled_check_is_not_feasible():
    f, r = overall_feasibility(unmodelled_checks())
    assert f is Feasibility.UNASSESSED and r == (Reason.NOT_MODELLED,)
    f, r = overall_feasibility([])
    assert f is Feasibility.UNASSESSED and r == (Reason.NOT_MODELLED,)


def test_overall_all_not_applicable_is_not_applicable():
    f, _ = overall_feasibility(
        [Check("stroke", Outcome.NOT_APPLICABLE, reason=Reason.SINGLE_POSE)]
    )
    assert f is Feasibility.NOT_APPLICABLE


def test_overall_unknown_never_becomes_feasible_end_to_end():
    hw = replace(SYN, max_push_N=None)
    checks = [
        check_force_limit(1.0, hw, unknown_reason=UNK),
        check_length_range(0.04, hw, unknown_reason=MISSING),
        check_stroke([0.03], hw, unknown_reason=MISSING),
    ]
    f, r = overall_feasibility(checks)
    assert f is Feasibility.UNASSESSED and Reason.LIMIT_UNKNOWN in r


# ---- every unknown carries a reason (fix round 1) ----------------------------------------


def test_unknown_reason_is_required_on_every_check():
    # No default: a check that cannot name the upstream cause must not invent one.
    with pytest.raises(TypeError):
        check_force_limit(None, SYN)  # type: ignore[call-arg]
    with pytest.raises(TypeError):
        check_residual("PIP_flex", None, 1e-6)  # type: ignore[call-arg]
    with pytest.raises(TypeError):
        check_length_range(None, SYN)  # type: ignore[call-arg]
    with pytest.raises(TypeError):
        check_stroke([0.03, None], SYN)  # type: ignore[call-arg]


def test_unknown_value_uses_the_caller_reason():
    assert check_force_limit(None, SYN, unknown_reason=Reason.ZERO_LEVERAGE).reason is (
        Reason.ZERO_LEVERAGE
    )
    c = check_residual("PIP_flex", None, 1e-6, unknown_reason=Reason.LOAD_UNKNOWN)
    assert c.reason is Reason.LOAD_UNKNOWN
    assert check_length_range(None, SYN, unknown_reason=Reason.LOAD_UNKNOWN).reason is (
        Reason.LOAD_UNKNOWN
    )
    c = check_stroke([0.03, None], SYN, unknown_reason=Reason.LOAD_UNKNOWN)
    assert c.reason is Reason.LOAD_UNKNOWN


def test_unknown_reason_is_keyword_only():
    with pytest.raises(TypeError):
        check_force_limit(None, SYN, Reason.LOAD_UNKNOWN, unknown_reason=UNK)  # type: ignore[misc]


def test_caller_reason_reaches_overall_feasibility():
    checks = [
        check_force_limit(None, SYN, unknown_reason=Reason.LOAD_UNKNOWN),
        check_length_range(None, SYN, unknown_reason=Reason.COINCIDENT_ENDPOINTS),
    ]
    f, r = overall_feasibility(checks)
    assert f is Feasibility.UNASSESSED
    assert r == (Reason.LOAD_UNKNOWN, Reason.COINCIDENT_ENDPOINTS)


def test_unknown_limit_keeps_limit_unknown_even_with_caller_reason():
    c = check_force_limit(1.0, None, unknown_reason=Reason.LOAD_UNKNOWN)
    assert c.reason is Reason.LIMIT_UNKNOWN


@pytest.mark.parametrize(
    ("field", "call"),
    [
        ("max_push_N", lambda hw: check_force_limit(1.0, hw, unknown_reason=UNK)),
        ("max_pull_N", lambda hw: check_force_limit(-1.0, hw, unknown_reason=UNK)),
        ("min_length_m", lambda hw: check_length_range(0.04, hw, unknown_reason=MISSING)),
        ("max_length_m", lambda hw: check_length_range(0.04, hw, unknown_reason=MISSING)),
        ("stroke_m", lambda hw: check_stroke([0.03, 0.04], hw, unknown_reason=MISSING)),
    ],
)
def test_negative_hardware_value_is_invalid_input(field, call):
    with pytest.raises(GripLabError) as e:
        call(replace(SYN, **{field: -0.001}))
    assert e.value.reason is Reason.INVALID_INPUT and e.value.field == field


def test_negative_hardware_value_is_rejected_even_when_value_unknown():
    with pytest.raises(GripLabError) as e:
        check_force_limit(None, replace(SYN, max_pull_N=-1.0), unknown_reason=UNK)
    assert e.value.field == "max_pull_N"


# ---- zero ratings and limits are real values, not unknowns (fix round 2) ------------------


def test_zero_force_rating_fails_any_force_and_passes_no_force():
    hw = replace(SYN, max_push_N=0.0, max_pull_N=0.0)
    over = check_force_limit(1.0, hw, unknown_reason=UNK)
    assert over.outcome is Outcome.FAIL and over.reason is Reason.FORCE_LIMIT_EXCEEDED
    assert over.threshold == 0.0
    assert check_force_limit(-1.0, hw, unknown_reason=UNK).outcome is Outcome.FAIL
    assert check_force_limit(0.0, hw, unknown_reason=UNK).outcome is Outcome.PASS


def test_zero_stroke_rating():
    hw = replace(SYN, stroke_m=0.0)
    assert check_stroke([0.03, 0.03], hw, unknown_reason=MISSING).outcome is Outcome.PASS
    over = check_stroke([0.03, 0.04], hw, unknown_reason=MISSING)
    assert over.outcome is Outcome.FAIL and over.reason is Reason.STROKE_EXCEEDED
    assert over.threshold == 0.0


def test_zero_length_limits():
    hw = replace(SYN, min_length_m=0.0, max_length_m=0.0)
    assert check_length_range(0.0, hw, unknown_reason=MISSING).outcome is Outcome.PASS
    above = check_length_range(0.001, hw, unknown_reason=MISSING)
    assert above.outcome is Outcome.FAIL and above.reason is Reason.LENGTH_OUT_OF_RANGE
    assert above.threshold == 0.0
    # A zero minimum is a known limit, so only the (unknown) maximum is missing.
    only_min = check_length_range(
        0.04, replace(SYN, min_length_m=0.0, max_length_m=None), unknown_reason=MISSING
    )
    assert only_min.outcome is Outcome.UNASSESSED and only_min.reason is Reason.LIMIT_UNKNOWN


# ---- single pose is decided before unknown handling (fix round 2) -------------------------


def test_stroke_single_pose_is_not_applicable_even_when_that_length_is_unknown():
    for lengths in ([None], [0.04], []):
        c = check_stroke(lengths, SYN, unknown_reason=MISSING)
        assert c.outcome is Outcome.NOT_APPLICABLE and c.reason is Reason.SINGLE_POSE


# ---- Task 15's exact check list, end to end (fix round 2) ---------------------------------

TARGET = "PIP_flex"
LENGTH_OK_M = 0.04
CROSS_OK = Check("transmission_vs_dLdq", Outcome.PASS, unit="m/rad")


def _task15_checks(sol, hw, length_m=LENGTH_OK_M, unknown_reason=Reason.LOAD_UNKNOWN):
    """The plan's Task 15 list: direction, force limit, length range, residual, cross-check,
    then the unmodelled items. `unknown_reason` is the upstream cause the pipeline passes."""
    return [
        check_direction(sol),
        check_force_limit(sol.force_N, hw, unknown_reason=unknown_reason),
        check_length_range(length_m, hw, unknown_reason=unknown_reason),
        check_residual(TARGET, sol.residual_Nm, T.residual_Nm, unknown_reason=unknown_reason),
        CROSS_OK,
        *unmodelled_checks(),
    ]


def _outcomes(checks):
    return {c.name: c.outcome for c in checks}


def test_task15_zero_leverage_keeps_its_cause_in_the_verdict():
    sol = solve_single_joint(0.035, 0.0, "push", T, TARGET, "ideal")
    checks = _task15_checks(sol, SYN, unknown_reason=sol.reason)
    o = _outcomes(checks)
    assert o["direction"] is Outcome.FAIL
    assert o[f"residual:{TARGET}"] is Outcome.FAIL
    assert o["force_limit"] is Outcome.UNASSESSED  # no force exists to compare
    feas, reasons = overall_feasibility(checks)
    assert feas is Feasibility.INFEASIBLE
    assert reasons == (Reason.ZERO_LEVERAGE, Reason.RESIDUAL_EXCEEDS_TOLERANCE)
    # The unassessed force limit names the real cause, never an invented one.
    assert {c.name: c.reason for c in checks}["force_limit"] is Reason.ZERO_LEVERAGE
    assert Reason.ASSISTANCE_UNRESOLVED not in reasons


def test_task15_forbidden_direction_is_infeasible_with_full_residual():
    sol = solve_single_joint(0.035, -0.010, "push", T, TARGET, "ideal")
    checks = _task15_checks(sol, SYN)
    o = _outcomes(checks)
    assert o["direction"] is Outcome.FAIL
    assert o["force_limit"] is Outcome.PASS  # |-3.5 N| is the unclamped required value
    assert o[f"residual:{TARGET}"] is Outcome.FAIL
    feas, reasons = overall_feasibility(checks)
    assert feas is Feasibility.INFEASIBLE
    assert reasons == (Reason.DIRECTION_NOT_ALLOWED, Reason.RESIDUAL_EXCEEDS_TOLERANCE)
    assert checks[0].value == pytest.approx(-3.5)


def test_task15_unknown_load_is_unassessed_with_load_unknown_throughout():
    sol = solve_single_joint(
        None, -0.010, "both", T, TARGET, "ideal", unknown_reason=Reason.LOAD_UNKNOWN
    )
    checks = _task15_checks(sol, SYN)
    o = _outcomes(checks)
    assert o["direction"] is o["force_limit"] is o[f"residual:{TARGET}"] is Outcome.UNASSESSED
    assert o["length_range"] is Outcome.PASS and o["transmission_vs_dLdq"] is Outcome.PASS
    feas, reasons = overall_feasibility(checks)
    assert feas is Feasibility.UNASSESSED
    assert reasons == (Reason.LOAD_UNKNOWN,)


def test_task15_feasible_synthetic_case():
    sol = solve_single_joint(0.035, -0.010, "both", T, TARGET, "ideal")
    checks = _task15_checks(sol, SYN)
    assert all(
        o is Outcome.PASS for n, o in _outcomes(checks).items() if n not in UNMODELLED
    )
    assert overall_feasibility(checks) == (Feasibility.FEASIBLE, ())
    assert [c.name for c in checks[-len(UNMODELLED):]] == list(UNMODELLED)


# ---- check_speed: the motion-wide speed rating ------------------------------------------------


def test_speed_over_the_rating_fails_at_the_measured_rate():
    hw = replace(SYN, speed_m_per_s=0.001)
    c = check_speed(0.477, hw, speed_reason=Reason.NOT_TIMED)
    assert c.name == "speed" and c.outcome is Outcome.FAIL and c.reason is Reason.SPEED_EXCEEDED
    assert c.value == 0.477 and c.threshold == 0.001 and c.unit == "m/s" and c.message


def test_speed_under_or_at_the_rating_passes():
    hw = replace(SYN, speed_m_per_s=0.5)
    under = check_speed(0.477, hw, speed_reason=Reason.NOT_TIMED)
    assert under.outcome is Outcome.PASS and under.reason is None and under.threshold == 0.5
    assert check_speed(0.5, hw, speed_reason=Reason.NOT_TIMED).outcome is Outcome.PASS  # inclusive
    assert check_speed(0.0, hw, speed_reason=Reason.NOT_TIMED).outcome is Outcome.PASS  # a real zero
    assert check_speed(0.5 + 1e-9, hw, speed_reason=Reason.NOT_TIMED).outcome is Outcome.FAIL


def test_speed_unknown_rating_or_no_hardware_is_unassessed_limit_unknown():
    for hw in (SYN, None):  # SYN has no speed rating
        c = check_speed(0.477, hw, speed_reason=Reason.NOT_TIMED)
        assert c.outcome is Outcome.UNASSESSED and c.reason is Reason.LIMIT_UNKNOWN
        assert c.value == 0.477 and c.threshold is None


@pytest.mark.parametrize("why", [Reason.NOT_TIMED, Reason.SINGLE_POSE, Reason.MISSING_FIELD])
def test_no_rate_is_not_applicable_with_the_summarys_speed_reason(why):
    c = check_speed(None, replace(SYN, speed_m_per_s=0.5), speed_reason=why)
    assert c.outcome is Outcome.NOT_APPLICABLE and c.reason is why
    assert c.value is None and c.unit == "m/s" and c.message
    assert check_speed(None, None, speed_reason=why).outcome is Outcome.NOT_APPLICABLE  # decided first


def test_speed_rejects_a_non_finite_rate_and_a_negative_rating():
    with pytest.raises(GripLabError) as ei:
        check_speed(NAN, SYN, speed_reason=Reason.NOT_TIMED)
    assert ei.value.reason is Reason.NON_FINITE
    with pytest.raises(GripLabError) as ei:
        check_speed(0.1, replace(SYN, speed_m_per_s=-1.0), speed_reason=Reason.NOT_TIMED)
    assert ei.value.reason is Reason.INVALID_INPUT


def test_speed_without_a_rate_needs_the_reason_it_is_missing():
    with pytest.raises(GripLabError) as ei:
        check_speed(None, SYN, speed_reason=None)
    assert ei.value.reason is Reason.INVALID_INPUT and ei.value.field == "speed_reason"
    assert check_speed(0.1, SYN, speed_reason=None).reason is Reason.LIMIT_UNKNOWN  # a rate needs none


# ---- without_hardware: "no hardware profile" is MISSING_FIELD, an unknown rating LIMIT_UNKNOWN ----


def test_stroke_unknown_length_without_a_reason_is_rejected_but_known_lengths_need_none():
    assert check_stroke([0.03, 0.05], SYN, unknown_reason=None).outcome is Outcome.PASS
    with pytest.raises(GripLabError) as ei:
        check_stroke([0.03, None], SYN, unknown_reason=None)
    assert ei.value.reason is Reason.INVALID_INPUT and ei.value.field == "unknown_reason"


def test_without_hardware_rewrites_only_an_unknown_limit_when_there_is_no_profile():
    unknown = check_speed(0.477, None, speed_reason=Reason.NOT_TIMED)
    assert unknown.reason is Reason.LIMIT_UNKNOWN
    c = without_hardware(unknown, None)
    assert c.outcome is Outcome.UNASSESSED and c.reason is Reason.MISSING_FIELD
    assert c.message == "the case has no hardware profile"
    assert (c.name, c.value, c.threshold, c.unit) == (unknown.name, 0.477, None, "m/s")


def test_without_hardware_leaves_a_profile_with_a_null_rating_alone():
    unknown = check_speed(0.477, SYN, speed_reason=Reason.NOT_TIMED)  # SYN has no speed rating
    assert without_hardware(unknown, SYN) is unknown
    assert unknown.reason is Reason.LIMIT_UNKNOWN


def test_without_hardware_leaves_every_other_result_alone():
    for c in (
        Check("x", Outcome.PASS),
        check_speed(None, None, speed_reason=Reason.NOT_TIMED),  # NOT_APPLICABLE, decided first
        check_force_limit(None, None, unknown_reason=Reason.LOAD_UNKNOWN),  # unknown force
        check_force_limit(0.0, None, unknown_reason=Reason.LOAD_UNKNOWN),  # a real zero passes
    ):
        assert without_hardware(c, None) is c
