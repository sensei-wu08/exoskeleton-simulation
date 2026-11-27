"""Holding demand and assistance target (G3.2, G3.4, G3.5, G3.6), analytic backend."""
import math
from dataclasses import replace

import numpy as np
import pytest

from griplab.core.analytic import PlanarFinger
from griplab.core.case import PointLoad, Scope, Tolerances
from griplab.core.demand import Demand, compute_demand
from griplab.core.kinematics import holding_torques, step_check
from griplab.core.states import GripLabError, Outcome, Reason

COORDS = ("MCP2_flex", "PIP_flex", "DIP_flex")
LENGTHS = (0.045, 0.025, 0.020)


@pytest.fixture
def finger_at_zero():
    f = PlanarFinger(LENGTHS)
    f.set_pose({n: 0.0 for n in COORDS})
    return f


@pytest.fixture
def finger_mcp90():
    f = PlanarFinger(LENGTHS)
    f.set_pose({"MCP2_flex": math.pi / 2, "PIP_flex": 0.0, "DIP_flex": 0.0})
    return f


@pytest.fixture
def load():
    return PointLoad("Iphalanx3", (0.01, 0.0, 0.0), (0.0, -1.0, 0.0), "ground", "test")


@pytest.fixture
def scope():
    return Scope(
        demand_coordinates=COORDS,
        target_coordinates=("PIP_flex",),
        human_contribution_Nm={"PIP_flex": 0.0},
        assist_fraction=1.0,
        supports="test support",
        exclusions=("grip force",),
    )


def test_planar_holding_equals_lever_arms(finger_at_zero, load, scope):
    d = compute_demand(finger_at_zero, load, scope, Tolerances())
    assert isinstance(d, Demand)
    assert d.coordinate_order == COORDS
    assert d.holding_Nm == pytest.approx((0.080, 0.035, 0.010), abs=1e-9)
    assert d.target_coordinates == ("PIP_flex",)
    assert d.assistance_Nm == pytest.approx((0.035,), abs=1e-9)
    assert d.step_check.outcome is Outcome.PASS
    assert d.reason is None
    assert d.force_frame == "ground"
    # finite-difference/solver noise varies with the numpy build; 1e-9 is the transmission noise floor (see docs/reproducibility-notes.md)
    assert d.contact_point_ground_m == pytest.approx((0.08, 0.0, 0.0), abs=1e-9)
    assert d.force_ground_N == pytest.approx((0.0, -1.0, 0.0), abs=1e-9)
    assert len(d.jacobian_m_per_rad) == 3 and all(len(r) == 3 for r in d.jacobian_m_per_rad)


def test_output_is_plain_python_floats(finger_at_zero, load, scope):
    d = compute_demand(finger_at_zero, load, scope, Tolerances())
    flat = list(d.holding_Nm) + list(d.assistance_Nm) + list(d.contact_point_ground_m)
    flat += list(d.force_ground_N) + [x for row in d.jacobian_m_per_rad for x in row]
    assert all(type(x) is float for x in flat)
    assert all(math.isfinite(x) for x in flat)
    assert isinstance(d.holding_Nm, tuple) and isinstance(d.jacobian_m_per_rad, tuple)


def test_zero_double_reverse_load_scaling(finger_at_zero, load, scope):
    tol = Tolerances()
    base = compute_demand(finger_at_zero, load, scope, tol).holding_Nm
    zero = compute_demand(finger_at_zero, replace(load, force_N=(0.0, 0.0, 0.0)), scope, tol)
    assert zero.holding_Nm == (0.0, 0.0, 0.0)
    assert all(math.copysign(1.0, x) == 1.0 for x in zero.holding_Nm)  # no -0.0
    assert zero.assistance_Nm == (0.0,) and math.copysign(1.0, zero.assistance_Nm[0]) == 1.0
    assert zero.step_check.outcome is Outcome.PASS
    twice = compute_demand(finger_at_zero, replace(load, force_N=(0.0, -2.0, 0.0)), scope, tol)
    assert twice.holding_Nm == pytest.approx(tuple(2 * x for x in base), abs=1e-9)
    rev = compute_demand(finger_at_zero, replace(load, force_N=(0.0, 1.0, 0.0)), scope, tol)
    assert rev.holding_Nm == pytest.approx(tuple(-x for x in base), abs=1e-9)


def test_unknown_human_contribution_stays_unresolved(finger_at_zero, load, scope):
    s = replace(scope, human_contribution_Nm={"PIP_flex": None})
    d = compute_demand(finger_at_zero, load, s, Tolerances())
    assert d.assistance_Nm == (None,) and d.holding_Nm is not None


def test_missing_human_contribution_stays_unresolved(finger_at_zero, load, scope):
    d = compute_demand(finger_at_zero, load, replace(scope, human_contribution_Nm={}), Tolerances())
    assert d.assistance_Nm == (None,) and d.holding_Nm is not None


def test_unknown_load(finger_at_zero, scope):
    d = compute_demand(finger_at_zero, None, scope, Tolerances())
    assert d.holding_Nm is None and d.reason is Reason.LOAD_UNKNOWN
    assert d.step_check.outcome is Outcome.UNASSESSED
    assert d.step_check.name == "derivative_step"
    assert d.step_check.reason is Reason.LOAD_UNKNOWN
    assert d.assistance_Nm == (None,)
    assert d.force_frame is None and d.contact_point_ground_m is None
    assert d.force_ground_N is None and d.jacobian_m_per_rad is None
    assert d.coordinate_order == COORDS and d.target_coordinates == ("PIP_flex",)


def test_body_frame_load_rotates_with_finger(finger_mcp90, load, scope):
    # Force [0,-1,0] in Iphalanx3 at MCP=90 deg becomes (1,0,0) in ground.
    # Point at (0, 0.080), joints at (0,0), (0,0.045), (0,0.070): tau = (p - j)_y.
    d = compute_demand(finger_mcp90, replace(load, force_frame="Iphalanx3"), scope, Tolerances())
    assert d.force_frame == "Iphalanx3"
    # finite-difference/solver noise varies with the numpy build; 1e-9 is the transmission noise floor (see docs/reproducibility-notes.md)
    assert d.force_ground_N == pytest.approx((1.0, 0.0, 0.0), abs=1e-9)
    assert d.contact_point_ground_m == pytest.approx((0.0, 0.080, 0.0), abs=1e-9)
    assert d.holding_Nm == pytest.approx((0.080, 0.035, 0.010), abs=1e-9)


def test_human_contribution_subtracted(finger_at_zero, load, scope):
    s = replace(scope, human_contribution_Nm={"PIP_flex": 0.010}, assist_fraction=0.5)
    d = compute_demand(finger_at_zero, load, s, Tolerances())
    assert d.assistance_Nm[0] == pytest.approx(0.5 * (0.035 - 0.010), abs=1e-9)
    assert d.assistance_Nm[0] == pytest.approx(0.0125, abs=1e-9)


def test_assistance_follows_target_order(finger_at_zero, load, scope):
    s = replace(
        scope,
        target_coordinates=("DIP_flex", "MCP2_flex", "PIP_flex"),
        human_contribution_Nm={"MCP2_flex": 0.0, "DIP_flex": 0.0},
    )
    d = compute_demand(finger_at_zero, load, s, Tolerances())
    assert d.target_coordinates == ("DIP_flex", "MCP2_flex", "PIP_flex")
    assert d.assistance_Nm[:2] == pytest.approx((0.010, 0.080), abs=1e-9)
    assert d.assistance_Nm[2] is None


def test_independent_moment_balance_at_general_pose(load, scope):
    # G3.6: r x F about each joint, with joint positions from the link lengths (not the Jacobian).
    a1, a2, a3 = 0.3, 0.5, 0.4
    f = PlanarFinger(LENGTHS)
    f.set_pose({"MCP2_flex": a1, "PIP_flex": a2, "DIP_flex": a3})
    th1, th2, th3 = a1, a1 + a2, a1 + a2 + a3
    j_mcp = np.zeros(3)
    j_pip = j_mcp + LENGTHS[0] * np.array([math.cos(th1), math.sin(th1), 0.0])
    j_dip = j_pip + LENGTHS[1] * np.array([math.cos(th2), math.sin(th2), 0.0])
    p = j_dip + 0.01 * np.array([math.cos(th3), math.sin(th3), 0.0])
    force = np.array([0.7, -1.3, 0.0])
    ld = replace(load, force_N=tuple(force))
    d = compute_demand(f, ld, scope, Tolerances())
    # finite-difference/solver noise varies with the numpy build; 1e-9 is the transmission noise floor (see docs/reproducibility-notes.md)
    assert d.contact_point_ground_m == pytest.approx(tuple(p), abs=1e-9)
    # The holding torque balances the load's moment: tau_hold = -(r x F)_z about each joint.
    expected = tuple(-np.cross(p - j, force)[2] for j in (j_mcp, j_pip, j_dip))
    assert d.holding_Nm == pytest.approx(expected, abs=1e-9)
    assert d.step_check.outcome is Outcome.PASS


class _SkewedJacobian:
    """Delegates to a real backend, but its Jacobian depends strongly on the step."""

    def __init__(self, inner):
        self._inner = inner

    def __getattr__(self, name):
        return getattr(self._inner, name)

    def point_jacobian(self, body, local, coordinates, step):
        J = self._inner.point_jacobian(body, local, coordinates, step)
        return J * (1.0 + step * 1e3)


class _StepTagged:
    """Delegates to a real backend; records each step and scales J by (1 + 10 * step), so the
    Jacobians from the two steps differ by ~5e-5 relative (inside the step-check allowance)."""

    def __init__(self, inner):
        self._inner = inner
        self.calls = []  # (step, returned J)

    def __getattr__(self, name):
        return getattr(self._inner, name)

    def point_jacobian(self, body, local, coordinates, step):
        J = self._inner.point_jacobian(body, local, coordinates, step) * (1.0 + 10.0 * step)
        self.calls.append((step, J))
        return J


def test_result_uses_fine_step_not_coarse(finger_at_zero, load, scope):
    tol = Tolerances()
    coarse, fine = tol.steps_rad
    assert fine < coarse
    b = _StepTagged(finger_at_zero)
    d = compute_demand(b, load, scope, tol)
    assert sorted(st for st, _ in b.calls) == sorted([coarse, fine])
    J_fine = next(J for st, J in b.calls if st == fine)
    J_coarse = next(J for st, J in b.calls if st == coarse)
    assert not np.allclose(J_fine, J_coarse, rtol=1e-6, atol=0.0)  # the tags are distinguishable
    assert np.array(d.jacobian_m_per_rad) == pytest.approx(J_fine, rel=1e-12, abs=1e-15)
    assert not np.array(d.jacobian_m_per_rad) == pytest.approx(J_coarse, rel=1e-6, abs=1e-15)
    force = np.array(d.force_ground_N)
    expected = tuple(holding_torques(J_fine, force))
    assert d.holding_Nm == pytest.approx(expected, rel=1e-12, abs=1e-15)
    assert d.step_check.outcome is Outcome.PASS


def test_step_check_failure_raises(finger_at_zero, load, scope):
    with pytest.raises(GripLabError) as e:
        compute_demand(_SkewedJacobian(finger_at_zero), load, scope, Tolerances())
    assert e.value.reason is Reason.STEP_CHECK_FAILED
    assert "allowed" in e.value.message
    # The message carries the failing check's own value and threshold.
    tol = Tolerances()
    skewed = _SkewedJacobian(finger_at_zero)
    force = finger_at_zero.vector_to_ground(load.force_frame, load.force_N)
    coarse, fine = tol.steps_rad
    tau = [
        holding_torques(skewed.point_jacobian(load.body, load.point_local_m, COORDS, st), force)
        for st in (fine, coarse)
    ]
    chk = step_check(tau[0], tau[1], tol.step_abs_Nm, tol.step_rel)
    assert chk.outcome is Outcome.FAIL
    assert f"{chk.value!r}" in e.value.message
    assert f"{chk.threshold!r}" in e.value.message


class _NanJacobian:
    """Delegates to a real backend, but its Jacobian is NaN."""

    def __init__(self, inner):
        self._inner = inner

    def __getattr__(self, name):
        return getattr(self._inner, name)

    def point_jacobian(self, body, local, coordinates, step):
        return np.full_like(self._inner.point_jacobian(body, local, coordinates, step), np.nan)


def test_non_finite_holding_torque_is_reported_as_non_finite(finger_at_zero, load, scope):
    with pytest.raises(GripLabError) as e:
        compute_demand(_NanJacobian(finger_at_zero), load, scope, Tolerances())
    assert e.value.reason is Reason.NON_FINITE
    assert "non-finite torque" in e.value.message


def test_step_check_failure_with_tight_tolerance(load, scope):
    # Real finite differences differ slightly between steps; an impossibly tight tolerance fails.
    tight = Tolerances(step_abs_Nm=1e-300, step_rel=1e-300)
    f = PlanarFinger(LENGTHS)
    f.set_pose({"MCP2_flex": 0.3, "PIP_flex": 0.5, "DIP_flex": 0.4})
    # Premise: the torques from the two steps genuinely differ (non-zero difference).
    force = f.vector_to_ground(load.force_frame, load.force_N)
    coarse, fine = tight.steps_rad
    tau_c = holding_torques(f.point_jacobian(load.body, load.point_local_m, COORDS, coarse), force)
    tau_f = holding_torques(f.point_jacobian(load.body, load.point_local_m, COORDS, fine), force)
    assert np.max(np.abs(tau_f - tau_c)) > 0.0
    # ...and exceeds the (tiny) allowance, so the check must fail.
    allow = tight.step_abs_Nm + tight.step_rel * np.abs(tau_f)
    assert np.any(np.abs(tau_f - tau_c) > allow)
    with pytest.raises(GripLabError) as e:
        compute_demand(f, load, scope, tight)
    assert e.value.reason is Reason.STEP_CHECK_FAILED


def test_pose_unchanged_after_compute_demand(load, scope):
    f = PlanarFinger(LENGTHS)
    pose = {"MCP2_flex": 0.3, "PIP_flex": 0.5, "DIP_flex": 0.4}
    f.set_pose(pose)
    compute_demand(f, load, scope, Tolerances())
    assert f.current_pose() == pose


def test_assumptions_copied_verbatim(finger_at_zero, load, scope):
    d = compute_demand(finger_at_zero, load, scope, Tolerances())
    assert set(d.assumptions) == {
        "supports", "human_contribution_Nm", "assist_fraction", "exclusions",
    }
    assert d.assumptions["supports"] == "test support"
    assert d.assumptions["human_contribution_Nm"] == {"PIP_flex": 0.0}
    assert d.assumptions["assist_fraction"] == 1.0
    assert d.assumptions["exclusions"] == ("grip force",)
    d.assumptions["human_contribution_Nm"]["PIP_flex"] = 9.0
    assert scope.human_contribution_Nm == {"PIP_flex": 0.0}
    # also present when the load is unknown
    d2 = compute_demand(finger_at_zero, None, scope, Tolerances())
    assert d2.assumptions == {
        "supports": "test support",
        "human_contribution_Nm": {"PIP_flex": 0.0},
        "assist_fraction": 1.0,
        "exclusions": ("grip force",),
    }


def test_unresolved_assistance_carries_reason_null_human(finger_at_zero, load, scope):
    s = replace(scope, human_contribution_Nm={"PIP_flex": None})
    d = compute_demand(finger_at_zero, load, s, Tolerances())
    assert d.assistance_Nm == (None,)
    assert d.reason is Reason.ASSISTANCE_UNRESOLVED


def test_unresolved_assistance_carries_reason_missing_human(finger_at_zero, load, scope):
    s = replace(scope, human_contribution_Nm={})
    d = compute_demand(finger_at_zero, load, s, Tolerances())
    assert d.assistance_Nm == (None,)
    assert d.reason is Reason.ASSISTANCE_UNRESOLVED


def test_partially_unresolved_assistance_carries_reason(finger_at_zero, load, scope):
    s = replace(
        scope,
        target_coordinates=("MCP2_flex", "PIP_flex"),
        human_contribution_Nm={"MCP2_flex": 0.0, "PIP_flex": None},
    )
    d = compute_demand(finger_at_zero, load, s, Tolerances())
    assert d.assistance_Nm[0] is not None and d.assistance_Nm[1] is None
    assert d.reason is Reason.ASSISTANCE_UNRESOLVED


def test_resolved_assistance_has_no_reason(finger_at_zero, load, scope):
    d = compute_demand(finger_at_zero, load, scope, Tolerances())
    assert None not in d.assistance_Nm
    assert d.reason is None


def test_load_unknown_wins_over_assistance_unresolved(finger_at_zero, scope):
    s = replace(scope, human_contribution_Nm={"PIP_flex": None})
    d = compute_demand(finger_at_zero, None, s, Tolerances())
    assert d.reason is Reason.LOAD_UNKNOWN


@pytest.mark.parametrize("load_is_none", [False, True])
def test_target_outside_demand_coordinates_is_invalid_input(
    finger_at_zero, load, scope, load_is_none
):
    s = replace(scope, target_coordinates=("PIP_flex", "WRIST_flex"))
    with pytest.raises(GripLabError) as e:
        compute_demand(finger_at_zero, None if load_is_none else load, s, Tolerances())
    assert e.value.reason is Reason.INVALID_INPUT
    assert e.value.field == "scope.target_coordinates"
    assert "WRIST_flex" in str(e.value)


# ---------------------------------------------------------------- input paths in errors


def test_unknown_load_body_reports_input_path(finger_at_zero, load, scope):
    bad = replace(load, body="Iphalanx9")
    with pytest.raises(GripLabError) as e:
        compute_demand(finger_at_zero, bad, scope, Tolerances())
    assert e.value.reason is Reason.BODY_NOT_FOUND
    assert e.value.field == "load.body"
    assert "Iphalanx9" in str(e.value)


def test_unknown_load_body_keeps_close_match_suggestion(finger_at_zero, load, scope):
    bad = replace(load, body="iphalanx3x")
    with pytest.raises(GripLabError) as e:
        compute_demand(finger_at_zero, bad, scope, Tolerances())
    assert e.value.field == "load.body"
    assert "did you mean" in str(e.value) and "Iphalanx3" in str(e.value)


def test_unknown_force_frame_reports_input_path(finger_at_zero, load, scope):
    bad = replace(load, force_frame="Nowhere")
    with pytest.raises(GripLabError) as e:
        compute_demand(finger_at_zero, bad, scope, Tolerances())
    assert e.value.reason is Reason.BODY_NOT_FOUND
    assert e.value.field == "load.force_frame"
    assert "Nowhere" in str(e.value)


def test_ground_and_body_force_frames_are_accepted(finger_at_zero, load, scope):
    for frame in ("ground", "Iphalanx3"):
        compute_demand(finger_at_zero, replace(load, force_frame=frame), scope, Tolerances())


def test_unknown_demand_coordinate_reports_scope_path(finger_at_zero, load, scope):
    s = replace(scope, demand_coordinates=COORDS + ("WRIST_flex",))
    with pytest.raises(GripLabError) as e:
        compute_demand(finger_at_zero, load, s, Tolerances())
    assert e.value.reason is Reason.COORDINATE_NOT_FOUND
    assert e.value.field == "scope.demand_coordinates"
    assert "WRIST_flex" in str(e.value)


def test_dependent_demand_coordinate_reports_scope_path(load, scope):
    class Dependent(PlanarFinger):
        def coordinate_range(self, name):
            if name == "DEP":
                raise GripLabError(Reason.DEPENDENT_COORDINATE, "'DEP' is a dependent coordinate", "DEP")
            return super().coordinate_range(name)

    f = Dependent(LENGTHS)
    s = replace(scope, demand_coordinates=COORDS + ("DEP",))
    with pytest.raises(GripLabError) as e:
        compute_demand(f, load, s, Tolerances())
    assert e.value.reason is Reason.DEPENDENT_COORDINATE
    assert e.value.field == "scope.demand_coordinates"


def test_misspelled_demand_coordinate_is_reported_even_without_load(finger_at_zero, scope):
    s = replace(scope, demand_coordinates=("PIP_flx",), target_coordinates=("PIP_flx",))
    with pytest.raises(GripLabError) as e:
        compute_demand(finger_at_zero, None, s, Tolerances())
    assert e.value.reason is Reason.COORDINATE_NOT_FOUND
    assert e.value.field == "scope.demand_coordinates"


def test_load_none_with_valid_scope_still_returns_unresolved_demand(finger_at_zero, scope):
    assert compute_demand(finger_at_zero, None, scope, Tolerances()).reason is Reason.LOAD_UNKNOWN


def test_load_on_ground_is_rejected_explicitly(finger_at_zero, load, scope):
    with pytest.raises(GripLabError) as e:
        compute_demand(finger_at_zero, replace(load, body="ground"), scope, Tolerances())
    assert e.value.reason is Reason.INVALID_INPUT
    assert e.value.field == "load.body"
    assert "load.body must be a body, not 'ground'" in str(e.value)


def test_step_check_names_which_demand_coordinate_is_worst(finger_at_zero, load, scope):
    d = compute_demand(finger_at_zero, load, scope, Tolerances())
    assert d.step_check.message is not None
    worst = d.step_check.message.removeprefix("worst element: ")
    assert worst in d.coordinate_order
