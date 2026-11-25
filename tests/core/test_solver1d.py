import dataclasses
import math

import pytest

from griplab.core.case import Tolerances
from griplab.core.solver1d import ForceSolution, solve_single_joint
from griplab.core.states import Feasibility, GripLabError, Reason

T = Tolerances()


def test_planar_pull_required():
    s = solve_single_joint(0.035, -0.010, "both", T, "PIP_flex", "ideal")
    assert s.force_N == pytest.approx(-3.5) and s.direction == "pull"
    assert s.produced_Nm == pytest.approx(0.035) and abs(s.residual_Nm) <= 1e-12
    assert s.feasibility is Feasibility.FEASIBLE and s.reason is None
    assert s.required_assist_Nm == 0.035 and s.transmission_m_per_rad == -0.010


def test_push_required():
    s = solve_single_joint(0.035, 0.010, "both", T, "PIP_flex", "ideal")
    assert s.force_N == pytest.approx(3.5) and s.direction == "push"
    assert s.feasibility is Feasibility.FEASIBLE
    s = solve_single_joint(-0.035, -0.010, "both", T, "PIP_flex", "ideal")
    assert s.force_N == pytest.approx(3.5) and s.direction == "push"


def test_push_only_cannot_pull_and_is_not_clamped():
    s = solve_single_joint(0.035, -0.010, "push", T, "PIP_flex", "ideal")
    assert s.feasibility is Feasibility.INFEASIBLE
    assert s.reason is Reason.DIRECTION_NOT_ALLOWED
    assert s.force_N == pytest.approx(-3.5) and s.direction == "pull"
    # Rule 4: the actuator supplies none of the forbidden torque, so all of it is residual.
    assert s.produced_Nm == 0.0
    assert s.residual_Nm == 0.035
    assert s.required_assist_Nm == 0.035


def test_pull_only_cannot_push_and_is_not_clamped():
    s = solve_single_joint(0.035, 0.010, "pull", T, "c", "s")
    assert s.feasibility is Feasibility.INFEASIBLE
    assert s.reason is Reason.DIRECTION_NOT_ALLOWED
    assert s.force_N == pytest.approx(3.5) and s.direction == "push"
    assert s.produced_Nm == 0.0 and s.residual_Nm == 0.035


@pytest.mark.parametrize(
    "allowed,tau,R",
    [
        ("push", 0.035, 0.010),
        ("pull", 0.035, -0.010),
        ("both", 0.035, 0.010),
        ("both", 0.035, -0.010),
    ],
)
def test_allowed_direction_is_feasible(allowed, tau, R):
    s = solve_single_joint(tau, R, allowed, T, "c", "s")
    assert s.feasibility is Feasibility.FEASIBLE and s.reason is None


def test_zero_demand_vs_zero_leverage():
    assert solve_single_joint(0.0, 0.0, "both", T, "c", "s").force_N == 0.0
    z = solve_single_joint(0.035, 1e-9, "both", T, "c", "s")
    assert z.force_N is None and z.reason is Reason.ZERO_LEVERAGE and z.residual_Nm == 0.035
    assert z.feasibility is Feasibility.INFEASIBLE
    assert z.produced_Nm == 0.0 and z.direction is None


def test_zero_demand_is_feasible_even_with_wrong_direction_allowed():
    s = solve_single_joint(0.0, -0.010, "push", T, "c", "s")
    assert s.feasibility is Feasibility.FEASIBLE and s.reason is None
    assert s.force_N == 0.0 and s.direction == "none"
    assert s.produced_Nm == 0.0 and s.residual_Nm == 0.0


def test_negative_zero_is_normalised():
    s = solve_single_joint(-0.0, 0.010, "both", T, "c", "s")
    assert math.copysign(1.0, s.force_N) == 1.0
    assert math.copysign(1.0, s.produced_Nm) == 1.0
    assert math.copysign(1.0, s.residual_Nm) == 1.0
    assert math.copysign(1.0, s.required_assist_Nm) == 1.0
    z = solve_single_joint(0.035, -0.0, "both", T, "c", "s")
    assert math.copysign(1.0, z.transmission_m_per_rad) == 1.0


def test_residual_tolerance_boundary():
    tol = T.residual_Nm
    at = solve_single_joint(tol, 0.010, "both", T, "c", "s")
    assert at.force_N == 0.0 and at.direction == "none" and at.residual_Nm == tol
    at_neg = solve_single_joint(-tol, 0.010, "both", T, "c", "s")
    assert at_neg.force_N == 0.0 and at_neg.residual_Nm == -tol
    above = solve_single_joint(tol * 1.01, 0.010, "both", T, "c", "s")
    assert above.force_N == pytest.approx(tol * 1.01 / 0.010) and above.direction == "push"
    assert above.force_N != 0.0


def test_tiny_demand_with_zero_leverage_is_feasible_zero():
    s = solve_single_joint(1e-9, 0.0, "both", T, "c", "s")
    assert s.force_N == 0.0 and s.feasibility is Feasibility.FEASIBLE and s.reason is None
    assert s.residual_Nm == 1e-9


def test_near_zero_leverage_boundary():
    nz = T.near_zero_R_m_per_rad
    just_below = solve_single_joint(0.035, nz * 0.99, "both", T, "c", "s")
    assert just_below.reason is Reason.ZERO_LEVERAGE and just_below.force_N is None
    below_neg = solve_single_joint(0.035, -nz * 0.99, "both", T, "c", "s")
    assert below_neg.reason is Reason.ZERO_LEVERAGE
    at = solve_single_joint(0.035, nz, "both", T, "c", "s")
    assert at.reason is None and at.force_N == pytest.approx(0.035 / nz)
    assert at.feasibility is Feasibility.FEASIBLE


def test_unresolved_assistance():
    s = solve_single_joint(None, 0.010, "both", T, "PIP_flex", "ideal")
    assert s.feasibility is Feasibility.UNASSESSED
    assert s.reason is Reason.ASSISTANCE_UNRESOLVED
    assert s.force_N is None and s.produced_Nm is None and s.residual_Nm is None
    assert s.required_assist_Nm is None and s.direction is None
    assert s.transmission_m_per_rad == 0.010


def test_unresolved_assistance_wins_over_bad_leverage():
    s = solve_single_joint(None, 0.0, "both", T, "c", "s")
    assert s.reason is Reason.ASSISTANCE_UNRESOLVED
    # R is non-finite: still an error, even when tau is unknown.
    with pytest.raises(GripLabError) as e:
        solve_single_joint(None, float("nan"), "both", T, "c", "s")
    assert e.value.reason is Reason.NON_FINITE


def test_support_assumption_recorded():
    s = solve_single_joint(0.035, 0.010, "both", T, "PIP_flex", "MCP held by external support")
    assert s.support_assumption == "MCP held by external support"
    assert s.coordinate == "PIP_flex"
    u = solve_single_joint(None, 0.010, "both", T, "DIP_flex", "ideal")
    assert u.support_assumption == "ideal" and u.coordinate == "DIP_flex"
    z = solve_single_joint(0.035, 0.0, "both", T, "MCP_flex", "rigid")
    assert z.support_assumption == "rigid" and z.coordinate == "MCP_flex"


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), -float("inf")])
def test_non_finite_tau_raises(bad):
    with pytest.raises(GripLabError) as e:
        solve_single_joint(bad, 0.010, "both", T, "c", "s")
    assert e.value.reason is Reason.NON_FINITE


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), -float("inf")])
def test_non_finite_R_raises(bad):
    with pytest.raises(GripLabError) as e:
        solve_single_joint(0.035, bad, "both", T, "c", "s")
    assert e.value.reason is Reason.NON_FINITE


@pytest.mark.parametrize("bad", ["x", "0.035", True, False, [0.035], object()])
def test_non_numeric_tau_raises_invalid_input(bad):
    with pytest.raises(GripLabError) as e:
        solve_single_joint(bad, 0.010, "both", T, "c", "s")
    assert e.value.reason is Reason.INVALID_INPUT and e.value.field == "tau_assist"


@pytest.mark.parametrize("bad", ["x", "0.01", None, True, False, [0.01], object()])
def test_non_numeric_R_raises_invalid_input(bad):
    with pytest.raises(GripLabError) as e:
        solve_single_joint(0.035, bad, "both", T, "c", "s")
    assert e.value.reason is Reason.INVALID_INPUT and e.value.field == "R"


def test_non_numeric_R_raises_even_when_tau_unresolved():
    with pytest.raises(GripLabError) as e:
        solve_single_joint(None, None, "both", T, "c", "s")
    assert e.value.reason is Reason.INVALID_INPUT and e.value.field == "R"


def test_ints_and_numpy_floats_are_accepted():
    import numpy as np

    s = solve_single_joint(1, 2, "both", T, "c", "s")
    assert s.force_N == 0.5 and type(s.force_N) is float
    n = solve_single_joint(np.float64(0.035), np.float32(0.5), "both", T, "c", "s")
    assert type(n.force_N) is float and type(n.transmission_m_per_rad) is float


def test_overflowing_force_raises_instead_of_leaking_inf():
    with pytest.raises(GripLabError) as e:
        solve_single_joint(1e308, 1e-6, "both", T, "c", "s")
    assert e.value.reason is Reason.NON_FINITE


@pytest.mark.parametrize("bad", ["", "PUSH", "up", None, 1])
def test_invalid_allowed_direction_raises(bad):
    with pytest.raises(GripLabError) as e:
        solve_single_joint(0.035, 0.010, bad, T, "c", "s")
    assert e.value.reason is Reason.INVALID_INPUT and e.value.field == "allowed_direction"


def test_invalid_direction_rejected_even_when_unresolved():
    with pytest.raises(GripLabError) as e:
        solve_single_joint(None, 0.010, "sideways", T, "c", "s")
    assert e.value.field == "allowed_direction"


def test_directions_match_case_parser():
    from griplab.core import case, solver1d

    assert solver1d._DIRECTIONS == case._DIRECTIONS


def test_result_is_frozen_plain_floats():
    s = solve_single_joint(0.035, -0.010, "both", T, "c", "s")
    assert isinstance(s, ForceSolution)
    with pytest.raises(dataclasses.FrozenInstanceError):
        s.force_N = 1.0
    for v in (
        s.required_assist_Nm,
        s.transmission_m_per_rad,
        s.force_N,
        s.produced_Nm,
        s.residual_Nm,
    ):
        assert type(v) is float and math.isfinite(v)


def test_unknown_reason_is_keyword_only_and_defaults_to_assistance_unresolved():
    s = solve_single_joint(None, 0.010, "both", T, "c", "s")
    assert s.reason is Reason.ASSISTANCE_UNRESOLVED
    with pytest.raises(TypeError):
        args = (None, 0.010, "both", T, "c", "s", Reason.LOAD_UNKNOWN)
        solve_single_joint(*args)  # type: ignore[misc]


def test_unknown_reason_is_used_for_an_unknown_demand():
    s = solve_single_joint(
        None, 0.010, "both", T, "c", "s", unknown_reason=Reason.LOAD_UNKNOWN
    )
    assert s.feasibility is Feasibility.UNASSESSED and s.reason is Reason.LOAD_UNKNOWN
    assert s.force_N is None and s.produced_Nm is None and s.residual_Nm is None


def test_unknown_reason_does_not_change_a_known_demand():
    s = solve_single_joint(
        0.035, 0.0, "both", T, "c", "s", unknown_reason=Reason.LOAD_UNKNOWN
    )
    assert s.reason is Reason.ZERO_LEVERAGE
    ok = solve_single_joint(
        0.035, 0.010, "both", T, "c", "s", unknown_reason=Reason.LOAD_UNKNOWN
    )
    assert ok.reason is None and ok.feasibility is Feasibility.FEASIBLE
