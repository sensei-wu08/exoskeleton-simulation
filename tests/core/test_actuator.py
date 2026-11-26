"""Direct-actuator geometry, signed transmission and leverage diagnostics (G4.1-G4.7)."""
from dataclasses import replace

import numpy as np
import pytest
from fixtures.seeds import COORDS3, DIP_DORSAL, MCP_DORSAL, PIP_DORSAL, PLANAR_1

from griplab.core.actuator import (
    ActuatorGeometry,
    actuator_geometry,
    endpoint_forces,
    endpoint_geometry,
    generalized_effect,
    transmission,
)
from griplab.core.case import Attachment, Tolerances
from griplab.core.states import GripLabError, Outcome, Reason, Source

TOL = Tolerances()
STEP = TOL.steps_rad[1]


def _mounts(a_body, a_pt, b_body, b_pt):
    return replace(PLANAR_1, a=Attachment(a_body, a_pt), b=Attachment(b_body, b_pt))


def _jacobians(finger, cand):
    ja = finger.point_jacobian(cand.a.body, cand.a.point_local_m, COORDS3, STEP)
    jb = finger.point_jacobian(cand.b.body, cand.b.point_local_m, COORDS3, STEP)
    return ja, jb


def test_planar_geometry_and_signed_transmission(finger0):
    g = actuator_geometry(finger0, PLANAR_1, COORDS3, ["PIP_flex"], TOL, "p0")
    assert isinstance(g, ActuatorGeometry)
    # finite-difference/solver noise varies with the numpy build; 1e-9 is the transmission noise floor (see docs/reproducibility-notes.md)
    assert g.length_m == pytest.approx(0.04, abs=1e-9)
    assert g.unit_e == pytest.approx((1, 0, 0))
    assert g.p_a_ground_m == pytest.approx((0.025, 0.01, 0.0))
    assert g.p_b_ground_m == pytest.approx((0.065, 0.01, 0.0))
    assert g.transmission_m_per_rad == pytest.approx((0.0, -0.010, 0.0), abs=1e-9)
    assert g.dl_dq_m_per_rad == pytest.approx((0.0, -0.010, 0.0), abs=1e-9)
    assert g.coordinate_order == COORDS3
    assert g.cross_check.name == "transmission_vs_dLdq"
    assert g.cross_check.outcome is Outcome.PASS
    assert g.candidate_id == "planar-1"
    assert g.source is Source.SYNTHETIC_FIXTURE
    assert g.warnings == ()
    # plain floats, no numpy types, in every geometry field
    fields = (
        g.p_a_ground_m, g.p_b_ground_m, g.unit_e, g.transmission_m_per_rad, g.dl_dq_m_per_rad
    )
    for field in fields:
        assert all(type(x) is float for x in field)
    assert type(g.length_m) is float


def test_geometry_restores_pose_exactly(finger0):
    # Exact here because the analytic backend restores exactly; on OpenSim the restore
    # re-assembles and dependent coordinates may move ~1e-16 (see actuator_geometry docstring).
    pose = {"MCP2_flex": 0.3, "PIP_flex": 0.7, "DIP_flex": 0.1}
    finger0.set_pose(pose)
    actuator_geometry(finger0, PLANAR_1, COORDS3, ["PIP_flex"], TOL, "p0")
    assert finger0.current_pose() == pose


def test_endpoint_forces_equal_opposite_and_effect_equals_R_f(finger0):  # G4.4 for +1, -1, 0 N
    ja, jb = _jacobians(finger0, PLANAR_1)
    e = np.array([1.0, 0.0, 0.0])
    for f in (1.0, -1.0, 0.0):
        fa, fb = endpoint_forces(f, e)
        assert fa + fb == pytest.approx([0, 0, 0], abs=0)
        assert fb == pytest.approx(f * e, abs=0)
        expected = transmission(ja, jb, e) * f
        # finite-difference/solver noise varies with the numpy build; 1e-9 is the transmission noise floor (see docs/reproducibility-notes.md)
        assert generalized_effect(ja, jb, fa, fb) == pytest.approx(expected, abs=1e-9)
    assert transmission(ja, jb, e) == pytest.approx([0.0, -0.010, 0.0], abs=1e-9)


def test_planar_moment_about_pip_matches(finger0):
    # G4.6: (B - joint2) x F_B, z-component = R_PIP f
    g = actuator_geometry(finger0, PLANAR_1, COORDS3, ["PIP_flex"], TOL, "p0")
    joint2 = finger0.point_in_ground("Iphalanx2", (0.0, 0.0, 0.0))
    r_pip = g.transmission_m_per_rad[1]
    for f in (1.0, -2.5, 0.0):
        _, fb = endpoint_forces(f, np.array(g.unit_e))
        moment = np.cross(np.array(g.p_b_ground_m) - joint2, fb)
        # r_pip comes from a finite-difference Jacobian (steps 1e-5 / 5e-6 rad), so it agrees
        # with the exact geometric moment only to FD noise (~1e-12 here, platform dependent).
        # 1e-9 matches the transmission tolerance used in the test above.
        assert moment[2] == pytest.approx(r_pip * f, abs=1e-9)
        # finite-difference/solver noise varies with the numpy build; 1e-9 is the transmission noise floor (see docs/reproducibility-notes.md)
        assert moment[:2] == pytest.approx([0.0, 0.0], abs=1e-9)


def test_endpoint_geometry_direct():
    length, e = endpoint_geometry(np.array([0.0, 0.0, 0.0]), np.array([0.0, 3e-3, 4e-3]), 1e-6)
    assert length == pytest.approx(5e-3, abs=1e-15)
    assert e == pytest.approx([0.0, 0.6, 0.8])


def test_endpoint_geometry_at_threshold_boundary():
    # exactly the minimum separation is allowed; strictly below raises
    length, _ = endpoint_geometry(np.zeros(3), np.array([1e-6, 0.0, 0.0]), 1e-6)
    assert length == pytest.approx(1e-6)
    with pytest.raises(GripLabError) as ei:
        endpoint_geometry(np.zeros(3), np.array([0.9e-6, 0.0, 0.0]), 1e-6)
    assert ei.value.reason is Reason.COINCIDENT_ENDPOINTS


def test_coincident_endpoints_error_not_nan(finger0):  # A and B at the same ground point
    # Iphalanx1 (0.045, 0, 0) is the PIP joint; Iphalanx2 (0, 0, 0) is the same ground point
    cand = _mounts("Iphalanx1", (0.045, 0.0, 0.0), "Iphalanx2", (0.0, 0.0, 0.0))
    with pytest.raises(GripLabError) as ei:
        actuator_geometry(finger0, cand, COORDS3, ["PIP_flex"], TOL, "p0")
    assert ei.value.reason is Reason.COINCIDENT_ENDPOINTS
    with pytest.raises(GripLabError) as ei2:
        endpoint_geometry(np.array([1.0, 2.0, 3.0]), np.array([1.0, 2.0, 3.0]), 1e-6)
    assert ei2.value.reason is Reason.COINCIDENT_ENDPOINTS


def test_same_body_rejected(finger0):
    cand = _mounts("Iphalanx1", (0.0, 0.01, 0.0), "Iphalanx1", (0.02, 0.01, 0.0))
    with pytest.raises(GripLabError) as ei:
        actuator_geometry(finger0, cand, COORDS3, ["PIP_flex"], TOL, "p0")
    assert ei.value.reason is Reason.SAME_BODY


def test_body_name_typo_suggests(finger0):  # Review Focus 3
    cand = _mounts("iphalanx1", (0.025, 0.01, 0.0), "Iphalanx2", (0.02, 0.01, 0.0))
    with pytest.raises(GripLabError) as ei:
        actuator_geometry(finger0, cand, COORDS3, ["PIP_flex"], TOL, "p0")
    assert ei.value.reason is Reason.BODY_NOT_FOUND
    assert "Iphalanx1" in ei.value.message
    # the B end is checked the same way
    cand_b = _mounts("Iphalanx1", (0.025, 0.01, 0.0), "IPHALANX2", (0.02, 0.01, 0.0))
    with pytest.raises(GripLabError) as ei_b:
        actuator_geometry(finger0, cand_b, COORDS3, ["PIP_flex"], TOL, "p0")
    assert ei_b.value.reason is Reason.BODY_NOT_FOUND and "Iphalanx2" in ei_b.value.message


def test_zero_leverage_warning(finger0):  # B on the PIP axis line so R_PIP = 0
    # A and B both on the x axis through the PIP joint: the line of action passes through it
    cand = _mounts("Iphalanx1", (0.025, 0.0, 0.0), "Iphalanx2", (0.02, 0.0, 0.0))
    g = actuator_geometry(finger0, cand, COORDS3, ["PIP_flex"], TOL, "pose-7")
    assert abs(g.transmission_m_per_rad[1]) < 1e-9
    zero = [m for r, m in g.warnings if r is Reason.ZERO_LEVERAGE]
    assert zero == ["PIP_flex at pose-7"]
    # every coordinate is ~0 here, so the whole actuator does nothing
    assert any(r is Reason.NO_TRANSMISSION for r, _ in g.warnings)
    assert g.cross_check.outcome is Outcome.PASS


def test_non_target_torque_warning(finger0):  # A on metacarpal2 -> MCP R != 0
    cand = _mounts("metacarpal2", (0.025, 0.01, 0.0), "Iphalanx2", (0.02, 0.01, 0.0))
    g = actuator_geometry(finger0, cand, COORDS3, ["PIP_flex"], TOL, "p0")
    assert g.transmission_m_per_rad == pytest.approx((-0.010, -0.010, 0.0), abs=1e-9)
    msgs = [m for r, m in g.warnings if r is Reason.NON_TARGET_TORQUE]
    assert msgs == ["MCP2_flex loaded; assumed held by ideal support"]
    assert not any(r is Reason.ZERO_LEVERAGE for r, _ in g.warnings)
    assert not any(r is Reason.NO_TRANSMISSION for r, _ in g.warnings)


def test_target_not_in_coordinates_rejected(finger0):
    with pytest.raises(GripLabError) as ei:
        actuator_geometry(finger0, PLANAR_1, ("MCP2_flex", "DIP_flex"), ["PIP_flex"], TOL, "p0")
    assert ei.value.reason is Reason.INVALID_INPUT


def test_cross_check_fails_when_transmission_disagrees(finger0, monkeypatch):
    # the cross-check really compares two independent computations
    real = finger0.point_jacobian

    def skewed(body, local, coordinates, step):
        return real(body, local, coordinates, step) * 1.01

    monkeypatch.setattr(finger0, "point_jacobian", skewed)
    g = actuator_geometry(finger0, PLANAR_1, COORDS3, ["PIP_flex"], TOL, "p0")
    assert g.cross_check.outcome is Outcome.FAIL
    assert g.cross_check.reason is Reason.STEP_CHECK_FAILED
    assert g.cross_check.name == "transmission_vs_dLdq"


class _FlakyBackend:
    """Delegates to a real backend, with injectable failures for the error paths."""

    def __init__(self, inner):
        self._inner = inner
        self.point_calls = 0
        self.fail_on_point_call: int | None = None
        self.nan_on_point_call: int | None = None
        self.nan_jacobian = False
        self.fail_restore_to: dict | None = None
        self.restore_calls = 0

    def __getattr__(self, name):
        return getattr(self._inner, name)

    def point_in_ground(self, body, local):
        self.point_calls += 1
        if self.point_calls == self.fail_on_point_call:
            raise RuntimeError("point query failed")
        if self.point_calls == self.nan_on_point_call:
            return np.array([np.nan, 0.0, 0.0])
        return self._inner.point_in_ground(body, local)

    def point_jacobian(self, body, local, coordinates, step):
        jac = self._inner.point_jacobian(body, local, coordinates, step)
        if self.nan_jacobian:
            jac = jac.copy()
            jac[0, 0] = np.nan
        return jac

    def set_pose(self, values, *, check_range=True):
        if self.fail_restore_to is not None and dict(values) == self.fail_restore_to:
            self.restore_calls += 1
            raise GripLabError(Reason.ASSEMBLY_MISMATCH, "restore failed")
        return self._inner.set_pose(values, check_range=check_range)


POSE = {"MCP2_flex": 0.3, "PIP_flex": 0.7, "DIP_flex": 0.1}


def test_pose_restored_exactly_when_error_inside_dl_dq_loop(finger0):
    finger0.set_pose(POSE)
    flaky = _FlakyBackend(finger0)
    flaky.fail_on_point_call = 7  # 2 endpoint queries, then the third coordinate's length
    with pytest.raises(RuntimeError, match="point query failed"):
        actuator_geometry(flaky, PLANAR_1, COORDS3, ["PIP_flex"], TOL, "p0")
    assert flaky.point_calls == 7  # the failure really happened inside the loop
    assert finger0.current_pose() == POSE


def test_failing_restore_does_not_mask_original_error(finger0):
    finger0.set_pose(POSE)
    flaky = _FlakyBackend(finger0)
    flaky.fail_on_point_call = 7
    flaky.fail_restore_to = dict(POSE)
    with pytest.raises(RuntimeError, match="point query failed") as ei:
        actuator_geometry(flaky, PLANAR_1, COORDS3, ["PIP_flex"], TOL, "p0")
    assert flaky.restore_calls == 1
    assert any("restoring the previous pose failed" in n for n in ei.value.__notes__)


def test_failing_restore_propagates_when_nothing_else_failed(finger0):
    finger0.set_pose(POSE)
    flaky = _FlakyBackend(finger0)
    flaky.fail_restore_to = dict(POSE)
    with pytest.raises(GripLabError) as ei:
        actuator_geometry(flaky, PLANAR_1, COORDS3, ["PIP_flex"], TOL, "p0")
    assert ei.value.reason is Reason.ASSEMBLY_MISMATCH and "restore failed" in ei.value.message


def test_non_finite_jacobian_raises_not_nan(finger0):
    flaky = _FlakyBackend(finger0)
    flaky.nan_jacobian = True
    with pytest.raises(GripLabError) as ei:
        actuator_geometry(flaky, PLANAR_1, COORDS3, ["PIP_flex"], TOL, "p0")
    assert ei.value.reason is Reason.NON_FINITE


def test_non_finite_length_in_dl_dq_raises_and_restores_pose(finger0):
    finger0.set_pose(POSE)
    flaky = _FlakyBackend(finger0)
    flaky.nan_on_point_call = 4  # p_b of the first perturbed length -> NaN length
    with pytest.raises(GripLabError) as ei:
        actuator_geometry(flaky, PLANAR_1, COORDS3, ["PIP_flex"], TOL, "p0")
    assert ei.value.reason is Reason.NON_FINITE
    assert finger0.current_pose() == POSE


def test_non_finite_endpoint_raises(finger0):
    flaky = _FlakyBackend(finger0)
    flaky.nan_on_point_call = 1
    with pytest.raises(GripLabError) as ei:
        actuator_geometry(flaky, PLANAR_1, COORDS3, ["PIP_flex"], TOL, "p0")
    assert ei.value.reason is Reason.NON_FINITE


@pytest.mark.opensim
def test_dorsal_seeds_on_real_model(backend, first_case):  # seed values: Global Constraints
    backend.set_pose(first_case.poses[0].values_rad)
    g = actuator_geometry(backend, PIP_DORSAL, COORDS3, ["PIP_flex"], TOL, "ref")
    assert g.cross_check.outcome is Outcome.PASS and g.source is Source.SYNTHETIC_FIXTURE
    # PIP only; dorsal -> flexion lengthens
    assert g.transmission_m_per_rad == pytest.approx((0.0, 0.003635, 0.0), abs=2e-6)
    full = actuator_geometry(
        backend, MCP_DORSAL, backend.independent_coordinates(), ["MCP2_flex"], TOL, "ref"
    )
    assert len(full.coordinate_order) == 10
    i = full.coordinate_order.index("MCP2_lateral")
    assert full.transmission_m_per_rad[i] == pytest.approx(0.0038, abs=3e-4)
    assert any(r is Reason.NON_TARGET_TORQUE and "MCP2_lateral" in m for r, m in full.warnings)
    assert g.length_m == pytest.approx(0.03569, abs=1e-4)
    # Lengths independent of the plan's seed probe (25.3 / 38.8 mm), to 0.01 mm.
    for seed, idx, r, length in [
        (DIP_DORSAL, 2, 0.005441, 0.02534),
        (MCP_DORSAL, 0, 0.005933, 0.03879),
    ]:
        geo = actuator_geometry(backend, seed, COORDS3, [COORDS3[idx]], TOL, "ref")
        assert geo.length_m == pytest.approx(length, abs=1e-5)
        R = geo.transmission_m_per_rad
        assert R[idx] == pytest.approx(r, abs=2e-6)
        assert all(abs(R[k]) < 1e-9 for k in range(3) if k != idx)


def test_empty_target_coordinates_is_invalid_input(finger0):
    with pytest.raises(GripLabError) as ei:
        actuator_geometry(finger0, PLANAR_1, COORDS3, [], TOL, "p0")
    assert ei.value.reason is Reason.INVALID_INPUT
    assert "target" in ei.value.message


def test_cross_check_pass_message_states_the_difference_and_tolerance(finger0):
    g = actuator_geometry(finger0, PLANAR_1, COORDS3, ["PIP_flex"], TOL, "p0")
    c = g.cross_check
    assert c.outcome is Outcome.PASS
    assert c.message and "dL/dq" in c.message
    assert "tolerance" in c.message
