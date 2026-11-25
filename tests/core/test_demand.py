"""Holding demand and assistance target (G3.2, G3.4, G3.5, G3.6), analytic backend."""
import math
from dataclasses import replace

import numpy as np
import pytest

from griplab.core.analytic import PlanarFinger
from griplab.core.case import PointLoad, Scope, Tolerances
from griplab.core.demand import Demand, compute_demand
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
    assert d.contact_point_ground_m == pytest.approx((0.08, 0.0, 0.0), abs=1e-12)
    assert d.force_ground_N == pytest.approx((0.0, -1.0, 0.0), abs=1e-12)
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
    d = compute_demand(finger_at_zero, load, replace(scope, human_contribution_Nm={"PIP_flex": None}), Tolerances())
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
    assert d.force_ground_N == pytest.approx((1.0, 0.0, 0.0), abs=1e-12)
    assert d.contact_point_ground_m == pytest.approx((0.0, 0.080, 0.0), abs=1e-12)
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
    assert d.contact_point_ground_m == pytest.approx(tuple(p), abs=1e-12)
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


def test_step_check_failure_raises(finger_at_zero, load, scope):
    with pytest.raises(GripLabError) as e:
        compute_demand(_SkewedJacobian(finger_at_zero), load, scope, Tolerances())
    assert e.value.reason is Reason.STEP_CHECK_FAILED
    assert "allowed" in e.value.message


def test_step_check_failure_with_tight_tolerance(load, scope):
    # Real finite differences differ slightly between steps; an impossibly tight tolerance fails.
    tight = Tolerances(step_abs_Nm=0.0, step_rel=0.0)
    f = PlanarFinger(LENGTHS)
    f.set_pose({"MCP2_flex": 0.3, "PIP_flex": 0.5, "DIP_flex": 0.4})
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
    assert set(d.assumptions) == {"supports", "human_contribution_Nm", "assist_fraction", "exclusions"}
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
