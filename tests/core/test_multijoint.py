"""Coupled multi-joint, multi-actuator solver (G9.1-G9.5). Core maths only; no OpenSim.

Non-unique and over-actuated cases assert invariants (residual, total force against a known
alternative, diagnostics), never a particular split of force between actuators: HiGHS may pick
a different optimal vertex on another platform.
"""
import itertools
import json
import math
from dataclasses import replace

import numpy as np
import pytest

from fixtures.seeds import SYN
from griplab.core.actuator import ActuatorGeometry
from griplab.core.case import Attachment, Candidate, Tolerances
from griplab.core.multijoint import (
    CoupledSolution,
    evaluate_coupled,
    force_bounds,
    solve_coupled,
    transmission_matrix,
    unassessed_solution,
    with_checks,
)
from griplab.core.states import Check, Feasibility, Outcome, Reason, Source
from griplab.report import to_jsonable

C2 = ("PIP_flex", "DIP_flex")
T = Tolerances()
INF = math.inf


def cand(cid="a", direction="both") -> Candidate:
    return Candidate(
        cid, Attachment("Iphalanx1", (0.0, 0.0, 0.0)), Attachment("Iphalanx2", (0.0, 0.0, 0.0)),
        direction, Source.SYNTHETIC_FIXTURE,
    )


def geo(cid="a", length=0.04, r=(0.01, 0.0), coords=C2, cross=Outcome.PASS) -> ActuatorGeometry:
    return ActuatorGeometry(
        candidate_id=cid, coordinate_order=tuple(coords), p_a_ground_m=(0.0, 0.0, 0.0),
        p_b_ground_m=(0.0, 0.0, length), length_m=length, unit_e=(0.0, 0.0, 1.0),
        transmission_m_per_rad=tuple(r), dl_dq_m_per_rad=tuple(r),
        cross_check=Check("transmission_vs_dLdq", cross, 0.0, 1e-6, "m/rad"),
        warnings=(), source=Source.SYNTHETIC_FIXTURE,
    )


def solve(R, tau, bounds=None, coords=C2, ids=None):
    R = np.asarray(R, dtype=float)
    n_act = R.shape[1]
    ids = ids or tuple("abcdefgh"[:n_act])
    bounds = bounds or [(-20.0, 20.0)] * n_act
    return solve_coupled("p", R, tau, bounds, coords, ids, T)


def forces(sol) -> np.ndarray:
    return np.array(sol.forces_N, dtype=float)


# ------------------------------------------------------------------ the solver's cases


def test_diagonal_exact_unique():
    s = solve(np.diag([-0.01, -0.008]), [0.035, 0.01])
    assert s.status == "exact" and s.objective == "min_total_force_L1"
    assert s.forces_N == pytest.approx((-3.5, -1.25), abs=1e-9)
    assert max(abs(r) for r in s.residual_Nm) <= 1e-9
    assert s.diagnostics == () and s.rank == 2
    assert s.coordinate_order == C2 and s.actuator_ids == ("a", "b")
    assert s.matrix_m_per_rad == ((-0.01, 0.0), (0.0, -0.008))


def test_exact_from_solve_alone_is_unassessed_not_feasible():
    # no limit has been checked yet, so nothing may call it feasible (hard rule 4)
    s = solve(np.diag([-0.01, -0.008]), [0.035, 0.01])
    assert s.checks == () and s.feasibility is Feasibility.UNASSESSED


def test_one_actuator_two_joints_is_approximate_with_residuals():
    s = solve([[-0.01], [-0.005]], [0.035, 0.0], [(-20, 20)])
    assert s.status == "approximate" and Reason.APPROXIMATE_ONLY in s.diagnostics
    assert max(map(abs, s.residual_Nm)) > 1e-6
    assert Reason.UNDER_ACTUATED in s.diagnostics and s.feasibility is Feasibility.INFEASIBLE
    assert s.objective == "bounded_least_squares"
    # the residuals are tau - R f for every row, both reported
    f = forces(s)
    assert s.residual_Nm == pytest.approx(
        (0.035 - (-0.01) * f[0], 0.0 - (-0.005) * f[0]), abs=1e-9
    )
    # the least-squares optimum: f = -(0.01*0.035)/(0.01^2+0.005^2) = -2.8
    assert f[0] == pytest.approx(-2.8, abs=1e-9)


def test_bounds_respected_push_only_needing_pull():
    s = solve([[-0.01, 0.0], [0.0, -0.01]], [0.035, 0.035], [(0, 20), (0, 20)])
    assert s.status == "approximate"
    assert all(abs(f) <= 1e-12 for f in s.forces_N)
    # exact: both forces sit on the 0 N bound, so each residual is the demand itself
    assert s.residual_Nm == pytest.approx((0.035, 0.035), abs=1e-12)
    assert s.feasibility is Feasibility.INFEASIBLE


def test_over_actuated_non_unique_uses_l1():
    R = np.array([[-0.01, -0.005, -0.002], [-0.002, -0.008, -0.01]])
    alternative = np.array([2.0, 3.0, 4.0])
    tau = R @ alternative
    s = solve(R, tau)
    assert s.status == "exact" and s.objective == "min_total_force_L1"
    assert Reason.OVER_ACTUATED in s.diagnostics and Reason.NON_UNIQUE in s.diagnostics
    assert Reason.RANK_DEFICIENT not in s.diagnostics and Reason.UNDER_ACTUATED not in s.diagnostics
    assert s.rank == 2
    f = forces(s)
    assert np.max(np.abs(R @ f - tau)) <= 1e-9
    assert np.sum(np.abs(f)) <= np.sum(np.abs(alternative)) + 1e-9
    # the L1 optimum is at a basic solution: two active columns, so enumerate them
    best = min(
        np.sum(np.abs(np.linalg.solve(R[:, list(cols)], tau)))
        for cols in itertools.combinations(range(3), 2)
    )
    assert np.sum(np.abs(f)) == pytest.approx(best, abs=1e-8)


def test_rank_deficient_parallel_columns():
    R = np.array([[-0.01, -0.02], [-0.004, -0.008]])
    tau = R @ np.array([1.0, 1.0])
    s = solve(R, tau)
    assert Reason.RANK_DEFICIENT in s.diagnostics and Reason.NON_UNIQUE in s.diagnostics
    assert s.rank == 1
    assert s.status == "exact"
    f = forces(s)
    assert np.max(np.abs(R @ f - tau)) <= 1e-9
    assert np.sum(np.abs(f)) <= 2.0 + 1e-9  # the known alternative (1, 1); the L1 minimum is 1.5


def test_unresolved_demand_not_solved():
    s = solve(np.diag([-0.01, -0.008]), [0.035, None])
    assert s.status == "unassessed" and s.diagnostics == (Reason.ASSISTANCE_UNRESOLVED,)
    assert s.forces_N == (None, None) and s.produced_Nm == (None, None)
    assert s.residual_Nm == (None, None)
    assert s.feasibility is Feasibility.UNASSESSED


def test_zero_rating_is_a_limit_not_unlimited():
    hw = replace(SYN, max_push_N=0.0, max_pull_N=0.0)
    lo, hi = force_bounds(cand(direction="both"), hw)
    assert (lo, hi) == (0.0, 0.0) and not math.copysign(1.0, lo) < 0
    assert force_bounds(cand(direction="push"), hw) == (0.0, 0.0)
    assert force_bounds(cand(direction="pull"), hw) == (0.0, 0.0)
    only = replace(SYN, max_push_N=0.0, max_pull_N=7.0)
    assert force_bounds(cand(direction="both"), only) == (-7.0, 0.0)


def test_force_bounds_by_direction():
    assert force_bounds(cand(direction="push"), SYN) == (0.0, 20.0)
    assert force_bounds(cand(direction="pull"), SYN) == (-20.0, 0.0)
    assert force_bounds(cand(direction="both"), SYN) == (-20.0, 20.0)


def test_force_bounds_unknown_rating_is_unbounded_not_zero():
    assert force_bounds(cand(direction="both"), None) == (-INF, INF)
    assert force_bounds(cand(direction="push"), None) == (0.0, INF)
    assert force_bounds(cand(direction="pull"), None) == (-INF, 0.0)
    half = replace(SYN, max_push_N=None)
    assert force_bounds(cand(direction="both"), half) == (-20.0, INF)


def test_fixed_actuator_lb_equals_ub():
    s = solve(np.diag([-0.01, -0.008]), [0.035, 0.01], [(0.0, 0.0), (-20, 20)])
    assert s.forces_N[0] == 0.0 and not math.copysign(1.0, s.forces_N[0]) < 0
    assert s.status == "approximate"  # row 0 cannot be met with a 0 N actuator
    # exact: actuator 0 is fixed at 0 N, so its residual is the demand itself
    assert s.residual_Nm[0] == pytest.approx(0.035, abs=1e-12)
    assert s.residual_Nm[1] == pytest.approx(0.0, abs=1e-9)  # actuator 1 is solved, not exact
    assert s.forces_N[1] == pytest.approx(-1.25, abs=1e-9)


def test_fixed_actuator_with_a_nonzero_value_is_subtracted_before_solving():
    # actuator a is pinned at 2 N, so b must make up the rest: R_b f_b = tau - R_a 2
    R = np.array([[-0.01, -0.004], [-0.003, -0.008]])
    tau = R @ np.array([2.0, 5.0])
    s = solve(R, tau, [(2.0, 2.0), (-20, 20)])
    assert s.status == "exact" and s.forces_N[0] == 2.0
    assert np.max(np.abs(R @ forces(s) - tau)) <= 1e-9
    # row 0 and row 1 cannot both be met by one free actuator unless consistent: they are here


def test_all_actuators_fixed_exact_when_the_residual_is_within_tolerance():
    R = np.diag([-0.01, -0.008])
    s = solve(R, [0.02, 0.016], [(-2.0, -2.0), (-2.0, -2.0)])
    assert s.status == "exact" and s.forces_N == (-2.0, -2.0)
    assert max(map(abs, s.residual_Nm)) <= T.residual_Nm


def test_all_actuators_fixed_approximate_when_it_misses():
    R = np.diag([-0.01, -0.008])
    s = solve(R, [0.035, 0.016], [(-2.0, -2.0), (-2.0, -2.0)])
    assert s.status == "approximate" and Reason.APPROXIMATE_ONLY in s.diagnostics
    assert s.forces_N == (-2.0, -2.0)
    # exact: both forces are fixed at -2 N, so the residual is plain arithmetic on the inputs
    assert s.residual_Nm == pytest.approx((0.035 - 0.02, 0.0), abs=1e-12)
    assert s.feasibility is Feasibility.INFEASIBLE


# ------------------------------------------------------------------ wide, bounded: invariants, never a particular split of force


def test_wide_over_actuated_where_bounds_make_exact_impossible_goes_to_bvls():
    R = np.array([[-0.010, -0.005, -0.008], [-0.002, -0.010, -0.006]])
    tau = np.array([0.35, 0.25])  # would need tens of N; every actuator is limited to 1 N
    bounds = [(-1.0, 1.0)] * 3
    s = solve(R, tau, bounds)
    assert s.status == "approximate" and s.objective == "bounded_least_squares"
    assert Reason.APPROXIMATE_ONLY in s.diagnostics and Reason.OVER_ACTUATED in s.diagnostics
    assert s.feasibility is Feasibility.INFEASIBLE
    f = forces(s)
    assert np.all(np.abs(f) <= 1.0 + 1e-12)
    res = tau - R @ f
    assert s.residual_Nm == pytest.approx(tuple(res), abs=1e-9)
    assert np.max(np.abs(res)) > 1e-3  # the residual is large and shown, never hidden
    # optimality invariant: no sampled feasible force vector has a smaller residual norm
    rng = np.random.default_rng(0)
    trials = rng.uniform(-1.0, 1.0, size=(20000, 3))
    corners = np.array(list(itertools.product((-1.0, 1.0), repeat=3)))
    others = np.vstack([trials, corners])
    assert np.linalg.norm(res) <= np.min(np.linalg.norm(tau - others @ R.T, axis=1)) + 1e-9


def test_wide_case_that_fits_inside_the_bounds_stays_exact():
    R = np.array([[-0.010, -0.005, -0.008], [-0.002, -0.010, -0.006]])
    tau = R @ np.array([2.0, 1.0, 0.5])
    s = solve(R, tau, [(-5.0, 5.0)] * 3)
    assert s.status == "exact" and np.max(np.abs(R @ forces(s) - tau)) <= 1e-9


# ------------------------------------------------------------------ degenerate shapes: no leverage is judged per row, |R| < 1e-6 m/rad


def test_a_row_with_no_leverage_is_rank_deficient_zero_leverage_and_still_solved():
    R = np.array([[-0.01, 0.0], [0.0, 0.0]])
    s = solve(R, [0.035, 0.01])
    assert Reason.ZERO_LEVERAGE in s.diagnostics and Reason.RANK_DEFICIENT in s.diagnostics
    assert s.status == "approximate"
    assert s.residual_Nm[0] == pytest.approx(0.0, abs=1e-9)
    # exact: the row has zero leverage, so its residual is the demand itself; shown, not hidden
    assert s.residual_Nm[1] == pytest.approx(0.01, abs=1e-12)


def test_a_row_below_the_near_zero_threshold_is_no_leverage_even_with_unbounded_forces():
    # 5e-7 m/rad is under near_zero_R (1e-6): the row has no leverage, so a 70 kN "exact"
    # answer through it would be wrong. The residual still uses the true matrix.
    R = np.array([[5e-7, 0.0], [0.0, -0.008]])
    s = solve(R, [0.035, 0.01], [(-INF, INF)] * 2)
    assert Reason.ZERO_LEVERAGE in s.diagnostics and Reason.RANK_DEFICIENT in s.diagnostics
    assert s.status == "approximate" and s.feasibility is Feasibility.INFEASIBLE
    assert s.residual_Nm[0] == pytest.approx(0.035, abs=1e-6)
    assert abs(s.forces_N[0]) < 1.0 and s.forces_N[1] == pytest.approx(-1.25, abs=1e-9)
    assert s.matrix_m_per_rad[0][0] == 5e-7  # the reported matrix is the true one


def test_near_zero_boundary_matches_the_single_joint_rule():
    # |R| < near_zero_R is no leverage everywhere (solver1d, actuator): exactly 1e-6 has leverage
    from griplab.core.multijoint import coupled_geometry

    nz = T.near_zero_R_m_per_rad
    unbounded = [(-INF, INF)] * 2
    on = solve(np.array([[nz, 0.0], [0.0, -0.008]]), [0.035, 0.01], unbounded)
    assert Reason.ZERO_LEVERAGE not in on.diagnostics and Reason.RANK_DEFICIENT not in on.diagnostics
    assert on.status == "exact" and on.forces_N[0] == pytest.approx(0.035 / nz, rel=1e-6)
    below = solve(np.array([[np.nextafter(nz, 0.0), 0.0], [0.0, -0.008]]), [0.035, 0.01], unbounded)
    assert Reason.ZERO_LEVERAGE in below.diagnostics and below.status == "approximate"
    # the geometry-level rule agrees at the same boundary
    for r, unchanged in ((nz, False), (float(np.nextafter(nz, 0.0)), True)):
        g = replace(geo("a", r=(r, 0.0)), warnings=((Reason.ZERO_LEVERAGE, "DIP_flex at p"),))
        assert (coupled_geometry(g, C2, T) is g) is unchanged


# ------------------------------------------------------------------ met within residual_Nm
# every row inside the tolerance is exact


BAND_OBJECTIVE = "min_total_force_L1_within_tolerance"


def test_dead_row_with_a_demand_inside_the_residual_tolerance_is_exact():
    s = solve([[0.01, 0.0], [0.0, 0.0]], [0.02, 5e-7])
    assert s.status == "exact" and s.objective == BAND_OBJECTIVE
    assert max(abs(r) for r in s.residual_Nm) <= T.residual_Nm
    assert Reason.APPROXIMATE_ONLY not in s.diagnostics


def test_unreachable_by_less_than_the_residual_tolerance_is_exact():
    s = solve([[0.01], [0.01]], [0.02, 0.0200005], [(-20.0, 20.0)])
    assert s.status == "exact" and s.objective == BAND_OBJECTIVE
    assert max(abs(r) for r in s.residual_Nm) <= T.residual_Nm


@pytest.mark.parametrize("tau", [-5e-7, -9e-7])
def test_push_only_tiny_pull_demand_matches_the_single_joint_solver(tau):
    from griplab.core.solver1d import solve_single_joint

    s = solve([[0.01]], [tau], [(0.0, 20.0)], coords=("PIP_flex",))
    assert s.status == "exact"
    assert s.forces_N == pytest.approx((0.0,), abs=1e-9)
    one = solve_single_joint(tau, 0.01, "push", T, "PIP_flex", "ideal")
    assert one.feasibility is Feasibility.FEASIBLE
    assert one.force_N == pytest.approx(0.0, abs=1e-9)


def test_the_linear_program_refuses_a_negative_band():
    from griplab.core.multijoint import _l1_exact

    R, tau, lo, hi = np.array([[0.01]]), np.array([0.02]), np.array([-20.0]), np.array([20.0])
    with pytest.raises(ValueError, match="band"):
        _l1_exact(R, tau, lo, hi, T.near_zero_R_m_per_rad, band=-1e-7)


def test_a_miss_just_beyond_the_tolerance_stays_approximate():
    # the best single force leaves 1.5e-6 N·m on each row, over the 1e-6 tolerance
    s = solve([[0.01], [0.01]], [0.02, 0.020003], [(-20.0, 20.0)])
    assert s.status == "approximate" and Reason.APPROXIMATE_ONLY in s.diagnostics


def test_a_force_over_its_rating_by_more_than_the_tolerance_stays_approximate():
    s = solve([[0.01]], [0.2000012], [(-20.0, 20.0)], coords=("PIP_flex",))
    assert s.status == "approximate" and Reason.APPROXIMATE_ONLY in s.diagnostics


def test_a_force_over_its_rating_by_less_than_the_tolerance_is_exact_within_tolerance():
    # Deliberate: 20.00004 N is needed from a 20 N actuator, and the shortfall at 20 N is inside
    # residual_Nm, so the set is met within tolerance just under the rating. The single-joint
    # solver checks the force against the rating and calls the same numbers infeasible.
    s = solve([[0.01]], [0.2000004], [(-20.0, 20.0)], coords=("PIP_flex",))
    assert s.status == "exact" and s.objective == BAND_OBJECTIVE
    assert s.forces_N[0] <= 20.0
    assert abs(s.residual_Nm[0]) <= T.residual_Nm


def test_a_dead_row_demand_beyond_the_tolerance_stays_approximate():
    s = solve([[0.01, 0.0], [0.0, 0.0]], [0.02, 2e-6])
    assert s.status == "approximate" and Reason.APPROXIMATE_ONLY in s.diagnostics


def test_evaluate_coupled_calls_an_in_tolerance_set_feasible():
    s = evaluated(
        [[0.01, 0.0], [0.0, 0.0]], [0.02, 5e-7],
        [geo("a"), geo("b", r=(0.0, 0.0))], [cand("a"), cand("b")],
    )
    assert s.status == "exact" and s.feasibility is Feasibility.FEASIBLE


def test_a_failed_solve_has_its_own_reason_everywhere(monkeypatch):
    def boom(*a, **k):
        raise RuntimeError("highs exploded")

    monkeypatch.setattr("griplab.core.multijoint.linprog", boom)
    s = solve(np.array([[-0.01, -0.005, -0.002], [-0.002, -0.008, -0.01]]), [0.035, 0.01])
    assert s.status == "unassessed" and s.diagnostics[0] is Reason.SOLVER_FAILED
    assert Reason.OVER_ACTUATED in s.diagnostics  # the shape facts are still reported
    ev = evaluate_coupled(s, [geo("a"), geo("b"), geo("c")], [cand("a"), cand("b"), cand("c")],
                          SYN, T, np.zeros((0, 3)), (), {c: None for c in C2})
    names = by_name(ev)
    assert names["direction:a"].reason is Reason.SOLVER_FAILED
    assert names["force_limit:b"].reason is Reason.SOLVER_FAILED
    assert names["residual:PIP_flex"].reason is Reason.SOLVER_FAILED


def test_a_non_finite_matrix_is_unassessed_with_non_finite_not_an_exception():
    R = np.array([[np.nan, 0.0], [0.0, -0.008]])
    s = solve(R, [0.035, 0.01])
    assert s.status == "unassessed" and s.diagnostics[0] is Reason.NON_FINITE
    assert s.forces_N == (None, None) and s.message and "not finite" in s.message
    assert s.matrix_m_per_rad == () and s.rank is None  # nothing non-finite is carried
    assert s.feasibility is Feasibility.UNASSESSED
    json.dumps(to_jsonable(s), allow_nan=False)
    ev = evaluate_coupled(s, [geo("a"), geo("b")], [cand("a"), cand("b")], SYN, T,
                          np.zeros((0, 2)), (), {c: None for c in C2})
    assert by_name(ev)["force_limit:a"].reason is Reason.NON_FINITE
    # a non-finite tau is the same: data, not a malformed call
    t = solve(np.diag([-0.01, -0.008]), [0.035, float("inf")])
    assert t.status == "unassessed" and t.diagnostics[0] is Reason.NON_FINITE


def test_zero_leverage_row_is_rank_deficient_even_with_more_rows_than_actuators():
    R = np.array([[-0.01], [0.0], [0.0]])
    s = solve(R, [0.035, 0.0, 0.0], [(-20, 20)], coords=("a", "b", "c"))
    assert Reason.ZERO_LEVERAGE in s.diagnostics and Reason.RANK_DEFICIENT in s.diagnostics
    assert Reason.UNDER_ACTUATED in s.diagnostics
    # nothing is asked of the no-leverage rows, so they are met; only the first row has a force
    assert s.status == "exact" and s.forces_N[0] == pytest.approx(-3.5, abs=1e-9)


def test_unexpected_solver_failure_is_unassessed_with_a_message(monkeypatch):
    def boom(*a, **k):
        raise RuntimeError("highs exploded")

    monkeypatch.setattr("griplab.core.multijoint.linprog", boom)
    s = solve(np.diag([-0.01, -0.008]), [0.035, 0.01])
    assert s.status == "unassessed" and s.forces_N == (None, None)
    assert s.message and "highs exploded" in s.message
    assert s.feasibility is Feasibility.UNASSESSED
    assert s.diagnostics  # never empty: a reason always comes with an unassessed result


@pytest.mark.parametrize("error", [ImportError, AttributeError, TypeError, NameError, OSError])
@pytest.mark.parametrize("part", ["linprog", "lsq_linear"])
def test_a_broken_scipy_raises_instead_of_reading_as_an_unsolved_pose(monkeypatch, part, error):
    def broken(*args, **kwargs):
        raise error("planted: SciPy is damaged")

    monkeypatch.setattr(f"griplab.core.multijoint.{part}", broken)
    with pytest.raises(error, match="planted"):
        solve(np.array([[0.01, 0.0], [0.0, 0.0]]), [0.02, 0.01])  # not solvable, so both parts are used


@pytest.mark.parametrize("error", [RuntimeError, ValueError, FloatingPointError, np.linalg.LinAlgError])
def test_a_numerical_failure_is_still_an_unsolved_pose(monkeypatch, error):
    def fails(*args, **kwargs):
        raise error("planted: no convergence")

    monkeypatch.setattr("griplab.core.multijoint.linprog", fails)
    s = solve(np.diag([-0.01, -0.008]), [0.035, 0.01])
    assert s.status == "unassessed" and s.diagnostics[0] is Reason.SOLVER_FAILED


def test_unassessed_solution_helper_carries_diagnostics_and_message():
    s = unassessed_solution(
        "p", C2, ("a", "b"), (Reason.COINCIDENT_ENDPOINTS,), "actuator 'b' failed: endpoints"
    )
    assert s.status == "unassessed" and s.diagnostics == (Reason.COINCIDENT_ENDPOINTS,)
    assert "'b'" in s.message and s.forces_N == (None, None)
    assert s.support_torque_Nm == {} and s.unassigned_demand_Nm == {}


# ------------------------------------------------------------------ matrix and tolerance


def test_transmission_matrix_rows_are_coordinates_columns_are_actuators():
    g1 = geo("a", r=(0.01, 0.002, 0.5), coords=("PIP_flex", "DIP_flex", "X"))
    g2 = geo("b", r=(0.003, 0.02, 0.6), coords=("PIP_flex", "DIP_flex", "X"))
    m = transmission_matrix([g1, g2], ["DIP_flex", "PIP_flex"])  # asked in another order
    assert m.shape == (2, 2)
    assert m.tolist() == [[0.002, 0.02], [0.01, 0.003]]


def test_transmission_matrix_unknown_coordinate_is_refused():
    from griplab.core.states import GripLabError

    with pytest.raises(GripLabError) as e:
        transmission_matrix([geo()], ["nope"])
    assert e.value.reason is Reason.COORDINATE_NOT_FOUND


def test_transmission_matrix_never_mixes_coordinate_orders():
    g1 = geo("a", r=(0.01, 0.002), coords=("PIP_flex", "DIP_flex"))
    g2 = geo("b", r=(0.003, 0.02), coords=("DIP_flex", "PIP_flex"))  # swapped on purpose
    m = transmission_matrix([g1, g2], ["PIP_flex", "DIP_flex"])
    assert m.tolist() == [[0.01, 0.02], [0.002, 0.003]]


# ------------------------------------------------------------------ evaluation


def evaluated(R, tau, geometries, candidates, hw=SYN, Rn=None, nt=("MCP2_lateral",),
              unassigned=None, bounds=None):
    sol = solve(R, tau, bounds or [force_bounds(c, hw) for c in candidates])
    Rn = np.zeros((len(nt), len(candidates))) if Rn is None else np.asarray(Rn, dtype=float)
    return evaluate_coupled(
        sol, geometries, candidates, hw, T, Rn, nt,
        unassigned if unassigned is not None else {c: 0.0 for c in C2},
    )


def two_actuators(**kw):
    R = np.diag([-0.01, -0.008])
    return evaluated(
        R, [0.035, 0.01], [geo("a", r=(-0.01, 0.0)), geo("b", r=(0.0, -0.008))],
        [cand("a"), cand("b")], **kw,
    )


def by_name(sol):
    return {c.name: c for c in sol.checks}


def test_evaluate_exact_within_every_limit_is_feasible():
    s = two_actuators()
    assert s.status == "exact" and s.feasibility is Feasibility.FEASIBLE
    names = by_name(s)
    for n in ("direction:a", "direction:b", "force_limit:a", "force_limit:b",
              "length_range:a", "length_range:b", "transmission_vs_dLdq:a",
              "transmission_vs_dLdq:b", "residual:PIP_flex", "residual:DIP_flex"):
        assert names[n].outcome is Outcome.PASS, n
    # the physical-review items are listed and never decide anything
    assert names["collision"].outcome is Outcome.UNASSESSED


def test_a_failed_cross_check_leaves_a_coupled_set_unassessed():
    R = np.diag([-0.01, -0.008])
    s = evaluated(
        R, [0.035, 0.01],
        [geo("a", r=(-0.01, 0.0), cross=Outcome.FAIL), geo("b", r=(0.0, -0.008))],
        [cand("a"), cand("b")],
    )
    assert s.status == "exact" and s.feasibility is Feasibility.UNASSESSED
    assert by_name(s)["transmission_vs_dLdq:a"].outcome is Outcome.UNASSESSED
    assert with_checks(s, []).feasibility is Feasibility.UNASSESSED


def test_unknown_limits_exact_is_unassessed_not_feasible():
    s = two_actuators(hw=None)
    assert s.status == "exact" and s.feasibility is Feasibility.UNASSESSED
    names = by_name(s)
    assert names["force_limit:a"].outcome is Outcome.UNASSESSED
    assert names["force_limit:a"].reason is Reason.MISSING_FIELD
    assert names["length_range:b"].reason is Reason.MISSING_FIELD


def test_coupled_length_out_of_range_is_infeasible():
    R = np.diag([-0.01, -0.008])
    s = evaluated(R, [0.035, 0.01], [geo("a", length=0.08, r=(-0.01, 0.0)), geo("b", r=(0.0, -0.008))],
                  [cand("a"), cand("b")])
    assert s.status == "exact"  # the solve itself is fine
    assert s.feasibility is Feasibility.INFEASIBLE
    assert by_name(s)["length_range:a"].outcome is Outcome.FAIL
    assert by_name(s)["length_range:b"].outcome is Outcome.PASS


def test_approximate_is_always_infeasible_after_evaluation():
    R = np.array([[-0.01], [-0.005]])
    sol = solve(R, [0.035, 0.0], [(-20, 20)], coords=C2)
    s = evaluate_coupled(sol, [geo("a", r=(-0.01, -0.005))], [cand("a")], SYN, T,
                         np.zeros((0, 1)), (), {c: 0.0 for c in C2})
    assert s.status == "approximate" and s.feasibility is Feasibility.INFEASIBLE
    assert by_name(s)["residual:PIP_flex"].outcome is Outcome.FAIL
    assert by_name(s)["residual:DIP_flex"].outcome is Outcome.FAIL


def test_approximate_stays_infeasible_even_if_every_check_passes(monkeypatch):
    # a bounded fallback is never 'feasible' (hard rule 3), whatever the individual checks say
    R = np.array([[-0.01, 0.0], [0.0, -0.008]])
    sol = solve(R, [0.035, 0.01])
    sol = replace(sol, status="approximate", objective="bounded_least_squares",
                  diagnostics=(Reason.APPROXIMATE_ONLY,))
    s = evaluate_coupled(sol, [geo("a"), geo("b", r=(0.0, 0.01))], [cand("a"), cand("b")], SYN, T,
                         np.zeros((1, 2)), ("MCP2_lateral",), {c: 0.0 for c in C2})
    assert all(c.outcome is not Outcome.FAIL for c in s.checks if c.name not in ("collision",))
    assert s.feasibility is Feasibility.INFEASIBLE


def test_a_wrong_direction_force_fails_the_direction_check():
    R = np.diag([-0.01, -0.008])
    sol = solve(R, [0.035, 0.01])  # solved with unbounded-direction bounds: f = (-3.5, -1.25)
    push_only = [cand("a", "push"), cand("b", "both")]
    s = evaluate_coupled(sol, [geo("a"), geo("b")], push_only, SYN, T, np.zeros((0, 2)), (),
                         {c: 0.0 for c in C2})
    assert by_name(s)["direction:a"].outcome is Outcome.FAIL
    assert by_name(s)["direction:a"].reason is Reason.DIRECTION_NOT_ALLOWED
    assert by_name(s)["direction:b"].outcome is Outcome.PASS
    assert s.feasibility is Feasibility.INFEASIBLE


def test_a_zero_force_passes_the_direction_check():
    R = np.diag([-0.01, -0.008])
    sol = solve(R, [0.0, 0.01])
    s = evaluate_coupled(sol, [geo("a"), geo("b")], [cand("a", "push"), cand("b")], SYN, T,
                         np.zeros((0, 2)), (), {c: 0.0 for c in C2})
    assert by_name(s)["direction:a"].outcome is Outcome.PASS


def test_unassessed_solution_evaluates_to_unassessed_checks_with_the_real_reason():
    R = np.diag([-0.01, -0.008])
    sol = solve(R, [0.035, None])
    s = evaluate_coupled(sol, [geo("a"), geo("b")], [cand("a"), cand("b")], SYN, T,
                         np.zeros((2, 2)), ("MCP2_lateral", "thumb_abd"), {c: None for c in C2})
    assert s.feasibility is Feasibility.UNASSESSED
    names = by_name(s)
    assert names["direction:a"].outcome is Outcome.UNASSESSED
    assert names["direction:a"].reason is Reason.ASSISTANCE_UNRESOLVED
    assert names["force_limit:a"].reason is Reason.ASSISTANCE_UNRESOLVED
    assert names["residual:PIP_flex"].outcome is Outcome.UNASSESSED
    # every non-target coordinate is present and unknown, never 0
    assert s.support_torque_Nm == {"MCP2_lateral": None, "thumb_abd": None}
    assert s.unassigned_demand_Nm == {"PIP_flex": None, "DIP_flex": None}


def test_support_torque_and_unassigned_demand_reported():
    R = np.diag([-0.01, -0.008])
    tau = [0.0175, 0.005]
    Rn = [[0.004, 0.0], [0.0, 0.0]]  # actuator a also loads MCP2_lateral
    s = evaluated(R, tau, [geo("a", r=(-0.01, 0.0)), geo("b", r=(0.0, -0.008))],
                  [cand("a"), cand("b")], Rn=Rn, nt=("MCP2_lateral", "thumb_abd"),
                  unassigned={"PIP_flex": 0.0175, "DIP_flex": 0.005})
    f = forces(s)
    assert f[0] == pytest.approx(-1.75, abs=1e-9)
    assert s.support_torque_Nm["MCP2_lateral"] == pytest.approx(0.004 * f[0], abs=1e-9)
    assert s.support_torque_Nm["MCP2_lateral"] != 0.0
    assert s.support_torque_Nm["thumb_abd"] == 0.0  # a real, known zero
    assert s.unassigned_demand_Nm == {"PIP_flex": 0.0175, "DIP_flex": 0.005}
    assert set(s.support_torque_Nm) == {"MCP2_lateral", "thumb_abd"}


def test_support_torque_does_not_make_the_result_infeasible():
    # the ideal supports absorb it (G9.5); it is reported, not judged
    s = two_actuators(Rn=[[0.004, 0.0]])
    assert s.feasibility is Feasibility.FEASIBLE and s.support_torque_Nm["MCP2_lateral"] != 0.0


def test_never_max_of_per_joint():
    R = np.array([[-0.01, -0.004], [-0.003, -0.008]])
    tau = np.array([0.035, 0.02])
    per_joint = tau / np.diag(R)  # what a per-joint solve would say: (-3.5, -2.5)
    s = solve(R, tau)
    f = forces(s)
    assert s.status == "exact" and np.max(np.abs(R @ f - tau)) <= 1e-9
    assert not np.allclose(f, per_joint, atol=0.1)
    assert max(abs(f)) < max(abs(per_joint))  # and it is not "the biggest per-joint force"
    assert f == pytest.approx(np.linalg.solve(R, tau), abs=1e-9)


# ------------------------------------------------------------------ serialisation and numerics


def test_infinite_bounds_never_reach_a_check_or_the_json():
    # no hardware: bounds are infinite, and that must not leak into any Check or the report
    s = two_actuators(hw=None)
    for c in s.checks:
        for v in (c.value, c.threshold):
            assert v is None or math.isfinite(v)
    text = json.dumps(to_jsonable(s), allow_nan=False)
    assert "Infinity" not in text and "NaN" not in text


def test_no_negative_zero_in_the_output():
    s = solve(np.diag([-0.01, -0.008]), [0.0, 0.01])
    assert not any(math.copysign(1.0, f) < 0 and f == 0.0 for f in s.forces_N)
    assert not any(math.copysign(1.0, r) < 0 and r == 0.0 for r in s.residual_Nm)


def test_forces_are_snapped_inside_their_bounds():
    # a limit-exact solution must not read as over the limit by solver noise
    R = np.diag([-0.01, -0.008])
    s = solve(R, [0.2, 0.01], [(-20.0, 20.0), (-20.0, 20.0)])
    assert abs(s.forces_N[0]) <= 20.0 and s.status == "exact"
    s2 = evaluated(R, [0.2, 0.01], [geo("a", r=(-0.01, 0.0)), geo("b", r=(0.0, -0.008))],
                   [cand("a"), cand("b")])
    assert by_name(s2)["force_limit:a"].outcome is Outcome.PASS


def test_precision_of_a_realistic_diagonal_system():
    # real-model scale: R about 4e-3 m/rad, forces of 10 N; each force within 1e-6 relative
    R = np.diag([0.00593, 0.00364, 0.00544])
    tau = np.array([0.0738, 0.0543, 0.0230])
    s = solve(R, tau, coords=("MCP2_flex", "PIP_flex", "DIP_flex"))
    f = forces(s)
    assert s.status == "exact"
    assert f == pytest.approx(tau / np.diag(R), rel=1e-9)
    assert np.max(np.abs(R @ f - tau)) <= 1e-9


def test_shape_mismatches_are_refused():
    from griplab.core.states import GripLabError

    with pytest.raises(GripLabError):
        solve_coupled("p", np.eye(2), [0.1], [(-1, 1)] * 2, C2, ("a", "b"), T)
    with pytest.raises(GripLabError):
        solve_coupled("p", np.eye(2), [0.1, 0.1], [(-1, 1)], C2, ("a", "b"), T)
    with pytest.raises(GripLabError):
        solve_coupled("p", np.eye(2), [0.1, 0.1], [(-1, 1)] * 2, C2, ("a",), T)


def test_solution_is_a_frozen_dataclass_with_the_brief_fields():
    s = solve(np.diag([-0.01, -0.008]), [0.035, 0.01])
    assert isinstance(s, CoupledSolution)
    with pytest.raises(Exception):
        s.status = "x"  # frozen
    for name in ("pose_id", "coordinate_order", "actuator_ids", "matrix_m_per_rad", "rank",
                 "status", "forces_N", "produced_Nm", "residual_Nm", "support_torque_Nm",
                 "unassigned_demand_Nm", "objective", "diagnostics", "checks", "feasibility",
                 "source", "message"):
        assert hasattr(s, name)
    assert s.source is None and s.message is None


def test_core_module_does_not_import_opensim():
    import griplab.core.multijoint as m

    src = open(m.__file__, encoding="utf-8").read()
    assert "import opensim" not in src and "from opensim" not in src


# ------------------------------------------------------------------ approximate result: a force held on a bound is unassessed


HELD = "held at its bound by the bounded fit; the required force is not known"


def approx_two(tau, directions=("both", "both"), hw=SYN):
    R = np.diag([-0.01, -0.008])
    cands = [cand("a", directions[0]), cand("b", directions[1])]
    return evaluated(R, tau, [geo("a", r=(-0.01, 0.0)), geo("b", r=(0.0, -0.008))], cands, hw=hw)


def test_a_pull_only_actuator_that_needs_a_push_is_held_at_its_bound_and_unassessed():
    # R is negative, so tau < 0 needs a push; a pull-only actuator can only sit at 0 N
    s = approx_two([-0.035, 0.01], directions=("pull", "both"))
    assert s.status == "approximate" and s.forces_N[0] == 0.0
    names = by_name(s)
    for n in ("direction:a", "force_limit:a"):
        assert names[n].outcome is Outcome.UNASSESSED, n
        assert names[n].reason is Reason.APPROXIMATE_ONLY and names[n].message == HELD, n
    assert s.feasibility is Feasibility.INFEASIBLE


def test_an_over_rating_load_leaves_the_actuator_on_its_rating_and_unassessed():
    s = approx_two([0.5, 0.01])  # needs 50 N from a 20 N actuator
    assert s.status == "approximate" and s.forces_N[0] == pytest.approx(-20.0, abs=1e-9)
    names = by_name(s)
    assert names["direction:a"].outcome is Outcome.UNASSESSED
    assert names["force_limit:a"].outcome is Outcome.UNASSESSED
    assert names["force_limit:a"].reason is Reason.APPROXIMATE_ONLY
    # the other actuator is inside its bounds: its checks are real
    assert names["force_limit:b"].outcome is Outcome.PASS
    assert s.feasibility is Feasibility.INFEASIBLE


def test_no_approximate_result_says_no_force_required_or_that_a_direction_is_allowed():
    for tau, dirs in (([-0.035, 0.01], ("pull", "both")), ([0.5, 0.01], ("both", "both")),
                      ([0.035, 0.0], ("both", "both"))):
        s = approx_two(tau, dirs)
        if s.status != "approximate":
            continue
        for c in s.checks:
            if c.name.startswith("direction:"):
                text = c.message or ""
                assert "no force required" not in text and "allowed" not in text, (c.name, text)


def test_a_zero_force_on_an_interior_value_in_an_approximate_result_is_not_a_requirement():
    # actuator b is at 0 N because tau_b = 0, which is inside its bounds; the other is capped.
    s = approx_two([0.5, 0.0])
    assert s.status == "approximate" and s.forces_N[1] == 0.0
    assert "no force required" not in (by_name(s)["direction:b"].message or "")
    limit = by_name(s)["force_limit:b"]
    assert "no force required" not in (limit.message or "") and "fitted" in (limit.message or "")
    assert limit.outcome is Outcome.PASS  # inside its rating, so the check itself still passes
    # and no check of any approximate result says it, whichever actuator or kind
    assert not any("no force required" in (c.message or "") for c in s.checks)


def test_an_exact_result_is_unchanged_by_ruling_15():
    s = two_actuators()
    assert by_name(s)["direction:a"].message == "required push is allowed" or \
        by_name(s)["direction:a"].message == "required pull is allowed"
    assert by_name(s)["force_limit:a"].outcome is Outcome.PASS


# ------------------------------------------------------------------ direction changes between exactly solved poses


def exact_at(pose_id, forces, ids=("a", "b")):
    R = np.diag([-0.01, -0.008])
    tau = R @ np.array(forces, dtype=float)
    return replace(solve(R, list(tau), ids=ids), pose_id=pose_id)


def test_direction_changes_between_consecutive_exact_poses():
    from griplab.core.multijoint import coupled_direction_changes

    sols = [exact_at("p1", (3.0, 1.0)), exact_at("p2", (2.0, 1.0)), exact_at("p3", (-2.0, 1.0)),
            exact_at("p4", (-1.0, -1.0))]
    ch = coupled_direction_changes(sols)
    assert [(c.actuator_id, c.previous_pose_id, c.pose_id) for c in ch] == [
        ("a", "p2", "p3"), ("b", "p3", "p4")]
    first = ch[0]
    assert first.reason is Reason.FORCE_DIRECTION_CHANGE
    assert (first.previous_direction, first.direction) == ("push", "pull")
    assert "discrete samples only; no continuous-motion guarantee" in first.message
    assert "'a'" in first.message and "p2" in first.message and "p3" in first.message


def test_direction_changes_skip_zero_forces_and_non_exact_poses():
    from griplab.core.multijoint import coupled_direction_changes

    approx = replace(exact_at("p2", (-5.0, 1.0)), status="approximate")
    unassessed = unassessed_solution("p3", C2, ("a", "b"), (Reason.LOAD_UNKNOWN,))
    sols = [exact_at("p1", (3.0, 1.0)), approx, unassessed, None, exact_at("p4", (0.0, 1.0)),
            exact_at("p5", (4.0, 1.0))]
    assert coupled_direction_changes(sols) == ()  # 0 N is not a direction; approximate is not trusted
    sols = [exact_at("p1", (3.0, 1.0)), approx, exact_at("p4", (-4.0, 1.0))]
    ch = coupled_direction_changes(sols)
    assert [(c.actuator_id, c.previous_pose_id, c.pose_id) for c in ch] == [("a", "p1", "p4")]


def test_no_direction_change_with_one_pose_or_none():
    from griplab.core.multijoint import coupled_direction_changes

    assert coupled_direction_changes([]) == ()
    assert coupled_direction_changes([exact_at("p1", (3.0, 1.0))]) == ()
