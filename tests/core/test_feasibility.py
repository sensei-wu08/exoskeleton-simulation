from dataclasses import replace

import pytest

from griplab.core.feasibility import (
    UNMODELLED,
    check_direction,
    check_force_limit,
    check_length_range,
    check_residual,
    check_stroke,
    overall_feasibility,
    unmodelled_checks,
)
from griplab.core.case import Tolerances
from griplab.core.solver1d import solve_single_joint
from griplab.core.states import Check, Feasibility, GripLabError, Outcome, Reason
from tests.fixtures.seeds import SYN

NAN = float("nan")
INF = float("inf")


# ---- brief tests -------------------------------------------------------------------------


def test_synthetic_limits():
    assert check_force_limit(-3.5, SYN).outcome is Outcome.PASS
    assert check_force_limit(25.0, SYN).reason is Reason.FORCE_LIMIT_EXCEEDED
    assert check_length_range(0.04, SYN).outcome is Outcome.PASS
    assert check_length_range(0.08, SYN).outcome is Outcome.FAIL
    assert check_stroke([0.04], SYN).outcome is Outcome.NOT_APPLICABLE
    assert check_stroke([0.03, 0.09], SYN).reason is Reason.STROKE_EXCEEDED


def test_unknown_limit_is_unassessed_never_pass():
    c = check_force_limit(1.0, replace(SYN, max_push_N=None))
    assert c.outcome is Outcome.UNASSESSED


def test_one_failing_residual_blocks_feasibility():  # G7.2
    f, r = overall_feasibility(
        [Check("force_limit", Outcome.PASS), check_residual("PIP_flex", 1e-3, 1e-6)]
    )
    assert f is Feasibility.INFEASIBLE and Reason.RESIDUAL_EXCEEDS_TOLERANCE in r


def test_unmodelled_listed_but_do_not_block_modelled_feasibility():
    f, _ = overall_feasibility([Check("force_limit", Outcome.PASS), *unmodelled_checks()])
    assert f is Feasibility.FEASIBLE
    assert {c.name for c in unmodelled_checks()} == set(UNMODELLED)


# ---- force limit -------------------------------------------------------------------------


def test_force_limit_populates_every_field_on_push():
    c = check_force_limit(5.0, SYN)
    assert c.name == "force_limit" and c.outcome is Outcome.PASS
    assert c.value == 5.0 and c.threshold == 20.0 and c.unit == "N"
    assert c.reason is None and c.message
    assert type(c.value) is float and type(c.threshold) is float


def test_force_limit_pull_uses_magnitude_against_max_pull():
    hw = replace(SYN, max_push_N=100.0, max_pull_N=4.0)
    ok = check_force_limit(-4.0, hw)
    assert ok.outcome is Outcome.PASS and ok.threshold == 4.0 and ok.value == -4.0
    bad = check_force_limit(-4.5, hw)
    assert bad.outcome is Outcome.FAIL and bad.reason is Reason.FORCE_LIMIT_EXCEEDED
    assert bad.threshold == 4.0 and bad.value == -4.5


def test_force_limit_push_does_not_use_pull_rating():
    hw = replace(SYN, max_push_N=4.0, max_pull_N=100.0)
    assert check_force_limit(4.5, hw).outcome is Outcome.FAIL


def test_force_limit_inclusive_boundary_is_pass():
    assert check_force_limit(20.0, SYN).outcome is Outcome.PASS
    assert check_force_limit(-20.0, SYN).outcome is Outcome.PASS
    assert check_force_limit(20.000001, SYN).outcome is Outcome.FAIL
    assert check_force_limit(-20.000001, SYN).outcome is Outcome.FAIL


def test_force_limit_zero_passes():
    c = check_force_limit(0.0, SYN)
    assert c.outcome is Outcome.PASS and c.value == 0.0


def test_force_limit_zero_passes_even_with_no_hardware():
    # No force is required, so no rating can be exceeded.
    assert check_force_limit(0.0, None).outcome is Outcome.PASS
    assert check_force_limit(-0.0, replace(SYN, max_push_N=None, max_pull_N=None)).outcome is (
        Outcome.PASS
    )


def test_force_limit_none_force_is_unassessed():
    c = check_force_limit(None, SYN)
    assert c.outcome is Outcome.UNASSESSED and c.value is None and c.unit == "N"
    assert c.message


def test_force_limit_no_hardware_is_unassessed_limit_unknown():
    c = check_force_limit(3.0, None)
    assert c.outcome is Outcome.UNASSESSED and c.reason is Reason.LIMIT_UNKNOWN
    assert c.value == 3.0 and c.threshold is None


def test_force_limit_unknown_push_rating_only_affects_push():
    hw = replace(SYN, max_push_N=None)
    push = check_force_limit(1.0, hw)
    assert push.outcome is Outcome.UNASSESSED and push.reason is Reason.LIMIT_UNKNOWN
    assert push.threshold is None and push.value == 1.0
    assert check_force_limit(-1.0, hw).outcome is Outcome.PASS


def test_force_limit_unknown_pull_rating_only_affects_pull():
    hw = replace(SYN, max_pull_N=None)
    pull = check_force_limit(-1.0, hw)
    assert pull.outcome is Outcome.UNASSESSED and pull.reason is Reason.LIMIT_UNKNOWN
    assert pull.threshold is None and pull.value == -1.0
    assert check_force_limit(1.0, hw).outcome is Outcome.PASS


@pytest.mark.parametrize("bad", [NAN, INF, -INF])
def test_force_limit_non_finite_force_raises(bad):
    with pytest.raises(GripLabError) as e:
        check_force_limit(bad, SYN)
    assert e.value.reason is Reason.NON_FINITE


# ---- length range ------------------------------------------------------------------------


def test_length_range_fields_and_inclusive_bounds():
    c = check_length_range(0.04, SYN)
    assert c.name == "length_range" and c.outcome is Outcome.PASS
    assert c.value == 0.04 and c.unit == "m" and c.message and c.reason is None
    assert c.threshold in (0.020, 0.070)
    assert check_length_range(0.020, SYN).outcome is Outcome.PASS
    assert check_length_range(0.070, SYN).outcome is Outcome.PASS


def test_length_range_below_min_fails_with_min_threshold():
    c = check_length_range(0.019, SYN)
    assert c.outcome is Outcome.FAIL and c.reason is Reason.LENGTH_OUT_OF_RANGE
    assert c.threshold == 0.020 and c.value == 0.019


def test_length_range_above_max_fails_with_max_threshold():
    c = check_length_range(0.08, SYN)
    assert c.outcome is Outcome.FAIL and c.reason is Reason.LENGTH_OUT_OF_RANGE
    assert c.threshold == 0.070


def test_length_range_none_value_is_unassessed_with_missing_field():
    c = check_length_range(None, SYN)
    assert c.outcome is Outcome.UNASSESSED and c.reason is Reason.MISSING_FIELD
    assert c.value is None and c.message == "length unknown" and c.unit == "m"


def test_length_range_no_hardware_is_unassessed_limit_unknown():
    c = check_length_range(0.04, None)
    assert c.outcome is Outcome.UNASSESSED and c.reason is Reason.LIMIT_UNKNOWN
    assert c.threshold is None


def test_length_range_both_bounds_unknown():
    hw = replace(SYN, min_length_m=None, max_length_m=None)
    c = check_length_range(0.04, hw)
    assert c.outcome is Outcome.UNASSESSED and c.reason is Reason.LIMIT_UNKNOWN


def test_length_range_only_min_known():
    hw = replace(SYN, max_length_m=None)
    below = check_length_range(0.01, hw)
    assert below.outcome is Outcome.FAIL and below.reason is Reason.LENGTH_OUT_OF_RANGE
    assert below.threshold == 0.020
    inside = check_length_range(0.5, hw)  # the unknown max could still be violated
    assert inside.outcome is Outcome.UNASSESSED and inside.reason is Reason.LIMIT_UNKNOWN
    assert inside.threshold == 0.020 and inside.value == 0.5


def test_length_range_only_max_known():
    hw = replace(SYN, min_length_m=None)
    above = check_length_range(0.08, hw)
    assert above.outcome is Outcome.FAIL and above.reason is Reason.LENGTH_OUT_OF_RANGE
    assert above.threshold == 0.070
    inside = check_length_range(0.001, hw)
    assert inside.outcome is Outcome.UNASSESSED and inside.reason is Reason.LIMIT_UNKNOWN
    assert inside.threshold == 0.070


@pytest.mark.parametrize("bad", [NAN, INF])
def test_length_range_non_finite_raises(bad):
    with pytest.raises(GripLabError) as e:
        check_length_range(bad, SYN)
    assert e.value.reason is Reason.NON_FINITE


# ---- stroke ------------------------------------------------------------------------------


def test_stroke_value_is_max_minus_min_and_passes_inclusive():
    c = check_stroke([0.02, 0.045, 0.07], SYN)
    assert c.name == "stroke" and c.outcome is Outcome.PASS
    assert c.value == pytest.approx(0.05) and c.threshold == 0.050 and c.unit == "m"
    assert c.reason is None and c.message
    assert check_stroke([0.03, 0.05], SYN).outcome is Outcome.PASS


def test_stroke_float_noise_at_the_limit_still_passes():
    hw = replace(SYN, stroke_m=0.06)
    assert 0.07 - 0.01 > 0.06  # the subtraction really does overshoot in floating point
    assert check_stroke([0.01, 0.07], hw).outcome is Outcome.PASS
    assert check_stroke([0.01, 0.07 + 1e-9], hw).outcome is Outcome.FAIL


def test_stroke_exceeded_fails():
    c = check_stroke([0.03, 0.09], SYN)
    assert c.outcome is Outcome.FAIL and c.reason is Reason.STROKE_EXCEEDED
    assert c.value == pytest.approx(0.06)


def test_stroke_fewer_than_two_lengths_is_not_applicable():
    for lengths in ([], [0.04]):
        c = check_stroke(lengths, SYN)
        assert c.outcome is Outcome.NOT_APPLICABLE and c.reason is Reason.SINGLE_POSE
        assert c.unit == "m" and c.message


def test_stroke_unknown_rating_is_unassessed_limit_unknown():
    c = check_stroke([0.03, 0.09], replace(SYN, stroke_m=None))
    assert c.outcome is Outcome.UNASSESSED and c.reason is Reason.LIMIT_UNKNOWN
    assert c.value == pytest.approx(0.06) and c.threshold is None


def test_stroke_no_hardware_is_unassessed_limit_unknown():
    c = check_stroke([0.03, 0.04], None)
    assert c.outcome is Outcome.UNASSESSED and c.reason is Reason.LIMIT_UNKNOWN


def test_stroke_unknown_length_is_unassessed_and_named():
    c = check_stroke([0.03, None, 0.04], SYN)
    assert c.outcome is Outcome.UNASSESSED and c.value is None
    assert "1" in c.message and "unknown" in c.message


def test_stroke_unknown_length_never_dropped_even_if_known_ones_exceed():
    c = check_stroke([0.0, None, 1.0], SYN)
    assert c.outcome is Outcome.UNASSESSED


def test_stroke_single_known_with_unknown_is_unassessed_not_single_pose():
    assert check_stroke([0.03, None], SYN).outcome is Outcome.UNASSESSED


@pytest.mark.parametrize("bad", [NAN, INF])
def test_stroke_non_finite_raises(bad):
    with pytest.raises(GripLabError) as e:
        check_stroke([0.03, bad], SYN)
    assert e.value.reason is Reason.NON_FINITE


# ---- residual ----------------------------------------------------------------------------


def test_residual_pass_inclusive_and_fail():
    c = check_residual("PIP_flex", 1e-7, 1e-6)
    assert c.name == "residual:PIP_flex" and c.outcome is Outcome.PASS
    assert c.value == 1e-7 and c.threshold == 1e-6 and c.unit == "N·m" and c.message
    assert check_residual("PIP_flex", -1e-6, 1e-6).outcome is Outcome.PASS
    bad = check_residual("PIP_flex", -2e-6, 1e-6)
    assert bad.outcome is Outcome.FAIL and bad.reason is Reason.RESIDUAL_EXCEEDS_TOLERANCE
    assert bad.value == -2e-6 and bad.threshold == 1e-6


def test_residual_none_is_unassessed():
    c = check_residual("DIP_flex", None, 1e-6)
    assert c.name == "residual:DIP_flex" and c.outcome is Outcome.UNASSESSED
    assert c.value is None and c.threshold == 1e-6 and c.unit == "N·m"


@pytest.mark.parametrize("bad", [NAN, INF])
def test_residual_non_finite_raises(bad):
    with pytest.raises(GripLabError) as e:
        check_residual("PIP_flex", bad, 1e-6)
    assert e.value.reason is Reason.NON_FINITE
    with pytest.raises(GripLabError) as e:
        check_residual("PIP_flex", 0.0, bad)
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
    z = check_direction(_sol(0.035, 0.0, "both"))  # zero leverage: no force, no direction
    assert z.outcome is Outcome.UNASSESSED and z.reason is Reason.ZERO_LEVERAGE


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
    checks = [check_force_limit(1.0, hw), check_length_range(0.04, hw), check_stroke([0.03], hw)]
    f, r = overall_feasibility(checks)
    assert f is Feasibility.UNASSESSED and Reason.LIMIT_UNKNOWN in r


# ---- every unknown carries a reason (fix round 1) ----------------------------------------


def test_unknown_value_defaults_carry_a_reason():
    assert check_force_limit(None, SYN).reason is Reason.ASSISTANCE_UNRESOLVED
    assert check_residual("PIP_flex", None, 1e-6).reason is Reason.ASSISTANCE_UNRESOLVED
    assert check_length_range(None, SYN).reason is Reason.MISSING_FIELD
    assert check_stroke([0.03, None], SYN).reason is Reason.MISSING_FIELD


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
        check_force_limit(None, SYN, Reason.LOAD_UNKNOWN)  # type: ignore[misc]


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
        ("max_push_N", lambda hw: check_force_limit(1.0, hw)),
        ("max_pull_N", lambda hw: check_force_limit(-1.0, hw)),
        ("min_length_m", lambda hw: check_length_range(0.04, hw)),
        ("max_length_m", lambda hw: check_length_range(0.04, hw)),
        ("stroke_m", lambda hw: check_stroke([0.03, 0.04], hw)),
    ],
)
def test_negative_hardware_value_is_invalid_input(field, call):
    with pytest.raises(GripLabError) as e:
        call(replace(SYN, **{field: -0.001}))
    assert e.value.reason is Reason.INVALID_INPUT and e.value.field == field


def test_negative_hardware_value_is_rejected_even_when_value_unknown():
    with pytest.raises(GripLabError) as e:
        check_force_limit(None, replace(SYN, max_pull_N=-1.0))
    assert e.value.field == "max_pull_N"
