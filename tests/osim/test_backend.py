"""OpenSimBackend on the real Wrist_Model: pose, transforms, Jacobians (G2.1, G2.2, G2.5, G2.6)."""
import math
from dataclasses import replace

import numpy as np
import pytest

from griplab.core.backend import KinematicsBackend
from griplab.core.demand import compute_demand
from griplab.core.states import GripLabError, Outcome, Reason, Source
from model_helpers import backend_for, model_copy

pytestmark = pytest.mark.opensim

CONTACT = (0.001614, -0.023009, 0.004969)
# (vector, expected reason): wrong shape / non-numeric is INVALID_INPUT, NaN/inf is NON_FINITE
_BAD_VECTORS = [((1.0, 2.0), Reason.INVALID_INPUT), ((1.0, 2.0, 3.0, 4.0), Reason.INVALID_INPUT),
                (("a", "b", "c"), Reason.INVALID_INPUT), (None, Reason.INVALID_INPUT),
                ((0.0, float("nan"), 0.0), Reason.NON_FINITE), ((0.0, float("inf"), 0.0), Reason.NON_FINITE)]


def _q(b):
    """The backend's full generalised-coordinate vector (independent and dependent)."""
    q = b._state.getQ()
    return [q.get(i) for i in range(q.size())]


# --- reference point, coordinate rules, pose setting --------------------------------------------

def test_reference_contact_point(backend, first_case):
    backend.set_pose(first_case.poses[0].values_rad)
    p = backend.point_in_ground("Iphalanx3", (0.001614, -0.023009, 0.004969))
    # stays exact (1e-12) on purpose: runs only against the locked env (OpenSim) and is part of the reference gate
    assert p == pytest.approx([0.08301593223211562, 0.6217045645128026, 0.1398503476908885], abs=1e-12)


def test_ten_independent_coordinates(backend, first_case):
    first_case_pose_names = set(first_case.poses[0].values_rad)
    assert len(first_case_pose_names) == 10
    assert set(backend.independent_coordinates()) == first_case_pose_names


def test_out_of_range_rejected_not_clamped(backend, first_case):
    pose = dict(first_case.poses[0].values_rad, PIP_flex=math.radians(120))
    with pytest.raises(GripLabError) as e:
        backend.set_pose(pose)
    assert e.value.reason is Reason.INVALID_INPUT and "PIP_flex" in str(e.value)


def test_missing_coordinate_rejected(backend, first_case):
    pose = dict(first_case.poses[0].values_rad); del pose["thumb_flex"]
    with pytest.raises(GripLabError) as e:
        backend.set_pose(pose)
    assert e.value.reason is Reason.MISSING_FIELD and e.value.field == "thumb_flex"


def test_dependent_coordinate_rejected(backend):
    with pytest.raises(GripLabError) as e:
        backend.point_jacobian("Iphalanx3", (0, 0, 0), ["rotaxis_auxprfem_r3"], 1e-5)
    assert e.value.reason is Reason.DEPENDENT_COORDINATE


def test_state_restored_and_order_independent(backend, first_case):
    pose = first_case.poses[0].values_rad
    held = backend.set_pose(pose)
    q0 = _q(backend)
    a = backend.point_jacobian("Iphalanx3", CONTACT, ["PIP_flex"], 1e-5)
    assert _q(backend) == q0                 # exact Q restore, dependent coordinates included
    assert backend.point_jacobian("Iphalanx3", CONTACT, ["PIP_flex"], 1e-5).tolist() == a.tolist()
    backend.point_jacobian("Iphalanx2", (0.0, 0.0, 0.0), ["MCP2_flex", "flexion"], 1e-5)
    assert backend.current_pose() == held and _q(backend) == q0
    # Q is identical, but after perturbing the coupled wrist coordinate OpenSim's assembler keeps
    # internal state that shifts later assemblies within its 1e-12 accuracy. Divided by the 2e-5
    # difference span that bounds the Jacobian change by ~1e-7; observed 2.4e-9 on OpenSim 4.6.
    assert backend.point_jacobian("Iphalanx3", CONTACT, ["PIP_flex"], 1e-5) == pytest.approx(a, abs=1e-8)


def test_vector_rotates_point_translates(backend, first_case):  # G2.3 on the real model
    backend.set_pose(dict(first_case.poses[0].values_rad, deviation=0.2, flexion=0.3))
    for body in ("Iphalanx1", "Iphalanx3", "metacarpal2", "radius"):
        for v in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.01, -0.02, 0.03)):
            expected = backend.point_in_ground(body, v) - backend.point_in_ground(body, (0, 0, 0))
            # finite-difference/solver noise varies with the numpy build; 1e-9 is the transmission noise floor (see docs/reproducibility-notes.md)
            assert backend.vector_to_ground(body, v) == pytest.approx(expected, abs=1e-9)
        # a rotation keeps the length
        # finite-difference/solver noise varies with the numpy build; 1e-9 is the transmission noise floor (see docs/reproducibility-notes.md)
        assert np.linalg.norm(backend.vector_to_ground(body, (0.3, 0.4, 0.0))) == pytest.approx(0.5, abs=1e-9)


def test_jacobian_at_pip_90_real_model(backend, first_case):   # range-limit perturbation (review B1)
    backend.set_pose(dict(first_case.poses[0].values_rad, PIP_flex=math.radians(90)))
    q0 = _q(backend)
    assert np.all(np.isfinite(backend.point_jacobian("Iphalanx3", (0.001614, -0.023009, 0.004969), ["PIP_flex"], 1e-5)))
    assert _q(backend) == q0


def test_unknown_body_real_model(backend):
    for call in (lambda: backend.point_in_ground("iphalanx3", (0, 0, 0)),
                 lambda: backend.vector_to_ground("iphalanx3", (1, 0, 0)),
                 lambda: backend.point_jacobian("iphalanx3", (0, 0, 0), ["PIP_flex"], 1e-5)):
        with pytest.raises(GripLabError) as e:
            call()
        assert e.value.reason is Reason.BODY_NOT_FOUND and "Iphalanx3" in str(e.value)


def test_assembly_mismatch_on_constrained_copy(lm, first_case):   # G11.4 on the real model
    import opensim as osim

    pose = first_case.poses[0].values_rad
    model = model_copy(lm)
    probe = backend_for(lm, model)
    probe.set_pose(pose)
    p1_local, p3_local = (0.0, -0.02, 0.0), CONTACT
    dist = float(np.linalg.norm(probe.point_in_ground("Iphalanx3", p3_local)
                                - probe.point_in_ground("Iphalanx1", p1_local)))
    bodies = model.getBodySet()
    con = osim.ConstantDistanceConstraint(bodies.get("Iphalanx1"), osim.Vec3(*p1_local),
                                          bodies.get("Iphalanx3"), osim.Vec3(*p3_local), dist)
    con.setName("griplab_test_distance")
    model.addConstraint(con)
    b = backend_for(lm, model)

    held = b.set_pose(pose)            # the pose the distance was taken at still assembles
    far = dict(pose, PIP_flex=math.radians(5), DIP_flex=math.radians(5))
    with pytest.raises(GripLabError) as e:
        b.set_pose(far)
    # Observed on OpenSim 4.6: the distance constraint does not make PIP/DIP dependent, assembly
    # moves them instead, so the readback check catches it (no DEPENDENT_COORDINATE branch).
    assert e.value.reason is Reason.ASSEMBLY_MISMATCH, e.value
    assert "PIP_flex" in str(e.value) and "DIP_flex" in str(e.value)
    assert "requested" in str(e.value) and "actual" in str(e.value)
    after = b.current_pose()          # a rejected pose leaves the previous pose
    for name, v in held.items():
        assert after[name] == v, name


def test_wrist_coordinates_in_demand(backend, first_case):   # G9.6 / G2.5 on constrained wrist coordinates
    backend.set_pose(first_case.poses[0].values_rad)
    scope = replace(first_case.scope, demand_coordinates=("deviation", "flexion", "PIP_flex"))
    d = compute_demand(backend, first_case.load, scope, first_case.tolerances)
    assert d.step_check.outcome is Outcome.PASS and all(math.isfinite(t) for t in d.holding_Nm)


def test_dependent_coordinate_as_target_rejected(backend, first_case):
    backend.set_pose(first_case.poses[0].values_rad)
    scope = replace(first_case.scope, demand_coordinates=("auxprfem-auxprrud_coord",), target_coordinates=("auxprfem-auxprrud_coord",))
    with pytest.raises(GripLabError) as e:
        compute_demand(backend, first_case.load, scope, first_case.tolerances)
    assert e.value.reason is Reason.DEPENDENT_COORDINATE


def test_range_boundaries_accepted(backend, first_case):   # stored limits are rounded; 1e-6 rad slack
    for name, bound_deg in (("PIP_flex", -5), ("deviation", 35)):
        asked = dict(first_case.poses[0].values_rad, **{name: math.radians(bound_deg)})
        got = backend.set_pose(asked)
        assert got[name] == pytest.approx(math.radians(bound_deg), abs=1e-9)


# --- protocol details (mirroring the analytic backend) -------------------------------------------

def test_source_is_computed_and_satisfies_protocol(backend):
    assert backend.source is Source.COMPUTED
    assert isinstance(backend, KinematicsBackend)


def test_structure(backend):
    names = backend.body_names()
    assert "Iphalanx3" in names and "metacarpal2" in names and "ground" not in names
    assert backend.has_body("Iphalanx3") and not backend.has_body("ground") and not backend.has_body("iphalanx3")
    lo, hi = backend.coordinate_range("PIP_flex")
    assert lo == pytest.approx(math.radians(-5), abs=1e-6) and hi == pytest.approx(math.radians(90), abs=1e-6)
    with pytest.raises(GripLabError) as e:
        backend.coordinate_range("PIP_flexx")
    assert e.value.reason is Reason.COORDINATE_NOT_FOUND and "PIP_flex" in str(e.value)
    for dep in ("rotaxis_auxprfem_r3", "auxprfem-auxprrud_coord"):
        assert dep not in backend.independent_coordinates()


def test_set_pose_returns_readback(backend, first_case):
    pose = dict(first_case.poses[0].values_rad, deviation=0.2, flexion=-0.3)
    actual = backend.set_pose(pose)
    assert set(actual) == set(pose)
    for name, v in pose.items():
        assert actual[name] == pytest.approx(v, abs=1e-8)
    assert backend.current_pose() == actual


def test_out_of_range_message_format(backend, first_case):
    with pytest.raises(GripLabError) as e:
        backend.set_pose(dict(first_case.poses[0].values_rad, PIP_flex=math.radians(120)))
    assert str(e.value) == "PIP_flex=120° outside [-5°, 90°]" and e.value.field == "PIP_flex"


def test_slightly_beyond_range_rejected_but_check_range_false_accepts(backend, first_case):
    pose = first_case.poses[0].values_rad
    beyond = dict(pose, PIP_flex=math.radians(90) + 1e-5)
    with pytest.raises(GripLabError) as e:
        backend.set_pose(beyond)
    assert e.value.reason is Reason.INVALID_INPUT
    assert backend.set_pose(beyond, check_range=False)["PIP_flex"] == pytest.approx(beyond["PIP_flex"], abs=1e-8)


def test_unknown_and_dependent_names_in_set_pose(backend, first_case):
    pose = first_case.poses[0].values_rad
    with pytest.raises(GripLabError) as e:
        backend.set_pose(dict(pose, wrist_flex=0.0))
    assert e.value.reason is Reason.COORDINATE_NOT_FOUND and e.value.field == "wrist_flex"
    with pytest.raises(GripLabError) as e:
        backend.set_pose(dict(pose, rotaxis_auxprfem_r3=0.0))
    assert e.value.reason is Reason.DEPENDENT_COORDINATE and e.value.field == "rotaxis_auxprfem_r3"


def test_preflight_refuses_a_dependent_pose_coordinate(backend, first_case):
    from griplab.pipeline import preflight

    pose = first_case.poses[0]
    with_dependent = replace(pose, values_rad=dict(pose.values_rad, rotaxis_auxprfem_r3=0.0))
    case = replace(first_case, poses=(with_dependent,))
    with pytest.raises(GripLabError) as e:
        preflight(case, backend)
    assert e.value.reason is Reason.DEPENDENT_COORDINATE
    assert e.value.field == "poses[0].values.rotaxis_auxprfem_r3"


def test_non_numeric_and_non_finite(backend, first_case):
    pose = first_case.poses[0].values_rad
    for bad, reason in (("abc", Reason.INVALID_INPUT), (None, Reason.INVALID_INPUT),
                        (float("nan"), Reason.NON_FINITE), (float("inf"), Reason.NON_FINITE)):
        for check_range in (True, False):
            with pytest.raises(GripLabError) as e:
                backend.set_pose(dict(pose, DIP_flex=bad), check_range=check_range)
            assert e.value.reason is reason and e.value.field == "DIP_flex"
    # an out-of-range value listed before a NaN: the NaN is still NON_FINITE
    with pytest.raises(GripLabError) as e:
        backend.set_pose(dict(pose, MCP2_flex=5.0, thumb_flex=float("nan")))
    assert e.value.reason is Reason.NON_FINITE


def test_rejected_pose_leaves_previous_pose(backend, first_case):
    good = backend.set_pose(dict(first_case.poses[0].values_rad, flexion=0.2))
    for bad in (dict(good, PIP_flex=math.radians(120)), dict(good, DIP_flex=float("nan")),
                {k: v for k, v in good.items() if k != "MCP2_flex"}):
        with pytest.raises(GripLabError):
            backend.set_pose(bad)
        assert backend.current_pose() == good


def test_ground_is_identity(backend, first_case):
    backend.set_pose(first_case.poses[0].values_rad)
    assert backend.point_in_ground("ground", (0.1, 0.2, 0.3)).tolist() == [0.1, 0.2, 0.3]
    assert backend.vector_to_ground("ground", (1, 2, 3)).tolist() == [1.0, 2.0, 3.0]
    assert not backend.point_jacobian("ground", (0.1, 0, 0), ["PIP_flex", "flexion"], 1e-5).any()


def test_distal_coordinates_do_not_move_proximal_bodies(backend, first_case):
    backend.set_pose(first_case.poses[0].values_rad)
    J = backend.point_jacobian("Iphalanx1", (0.0, -0.02, 0.0), ["MCP2_flex", "PIP_flex", "DIP_flex"], 1e-5)
    assert np.linalg.norm(J[0]) > 1e-3
    # finite-difference/solver noise varies with the numpy build; 1e-9 is the transmission noise floor (see docs/reproducibility-notes.md)
    assert J[1] == pytest.approx([0, 0, 0], abs=1e-9) and J[2] == pytest.approx([0, 0, 0], abs=1e-9)


def test_jacobian_matches_finite_difference_of_point(backend, first_case):
    pose = first_case.poses[0].values_rad
    backend.set_pose(pose)
    J = backend.point_jacobian("Iphalanx3", CONTACT, ["PIP_flex", "deviation"], 5e-6)
    for row, name in enumerate(["PIP_flex", "deviation"]):
        h = 1e-4
        backend.set_pose(dict(pose, **{name: pose[name] + h}))
        plus = backend.point_in_ground("Iphalanx3", CONTACT)
        backend.set_pose(dict(pose, **{name: pose[name] - h}))
        minus = backend.point_in_ground("Iphalanx3", CONTACT)
        assert J[row] == pytest.approx((plus - minus) / (2 * h), abs=1e-6)


def test_jacobian_rejects_unknown_duplicate_coordinates(backend):
    with pytest.raises(GripLabError) as e:
        backend.point_jacobian("Iphalanx3", (0, 0, 0), ["PIP_flexx"], 1e-5)
    assert e.value.reason is Reason.COORDINATE_NOT_FOUND
    with pytest.raises(GripLabError) as e:
        backend.point_jacobian("Iphalanx3", (0, 0, 0), ["PIP_flex", "PIP_flex"], 1e-5)
    assert e.value.reason is Reason.INVALID_INPUT


@pytest.mark.parametrize("bad, reason", _BAD_VECTORS)
def test_malformed_vectors_rejected(backend, bad, reason):
    before = backend.current_pose()
    for call, word in ((lambda: backend.point_in_ground("Iphalanx1", bad), "local"),
                       (lambda: backend.point_in_ground("ground", bad), "local"),
                       (lambda: backend.vector_to_ground("Iphalanx1", bad), "vec"),
                       (lambda: backend.vector_to_ground("ground", bad), "vec"),
                       (lambda: backend.point_jacobian("Iphalanx3", bad, ["PIP_flex"], 1e-5), "local")):
        with pytest.raises(GripLabError) as e:
            call()
        assert e.value.reason is reason and word in str(e.value)
    assert backend.current_pose() == before


def test_pose_restored_after_failure_mid_perturbation(backend, first_case, monkeypatch):
    pose = backend.set_pose(dict(first_case.poses[0].values_rad, flexion=0.1))
    q0 = _q(backend)
    real = backend.point_in_ground
    calls = []

    def flaky(body, local):
        calls.append(body)
        if len(calls) == 2:
            raise RuntimeError("boom")
        return real(body, local)

    monkeypatch.setattr(backend, "point_in_ground", flaky)
    with pytest.raises(RuntimeError):
        backend.point_jacobian("Iphalanx3", CONTACT, ["PIP_flex"], 1e-5)
    monkeypatch.undo()
    assert len(calls) == 2
    assert backend.current_pose() == pose and _q(backend) == q0


def test_failed_restore_does_not_mask_the_original_error(lm, first_case, monkeypatch):
    b = backend_for(lm, model_copy(lm))
    b.set_pose(first_case.poses[0].values_rad)

    def broken_restore(saved_q):
        raise GripLabError(Reason.ASSEMBLY_MISMATCH, "cannot restore the previous pose: test")

    real_pig = b.point_in_ground
    calls = []

    def flaky(body, local):
        calls.append(body)
        if len(calls) == 2:
            raise RuntimeError("boom")
        return real_pig(body, local)

    monkeypatch.setattr(b, "_restore_q", broken_restore)
    monkeypatch.setattr(b, "point_in_ground", flaky)
    with pytest.raises(RuntimeError, match="boom") as e:      # point_jacobian: original kept
        b.point_jacobian("Iphalanx3", CONTACT, ["PIP_flex"], 1e-5)
    assert any("restoring the previous pose failed" in n for n in e.value.__notes__)

    monkeypatch.undo()
    b.set_pose(first_case.poses[0].values_rad)
    real_model = b._model

    class Exploding:                                          # set_pose: assembly and restore both fail
        def __getattr__(self, name):
            return getattr(real_model, name)

        def assemble(self, state):
            raise RuntimeError("SimTK Exception thrown: Failed to assemble")

        def realizePosition(self, state):
            raise RuntimeError("SimTK Exception thrown: stage error")

    b._model = Exploding()
    try:
        with pytest.raises(GripLabError) as e:
            b.set_pose(dict(first_case.poses[0].values_rad, PIP_flex=0.3))
    finally:
        b._model = real_model
    assert e.value.reason is Reason.ASSEMBLY_MISMATCH and "Failed to assemble" in str(e.value)
    assert any("restoring the previous pose failed" in n and "stage error" in n for n in e.value.__notes__)


def test_point_queries_never_leak_raw_opensim_errors(lm, first_case):
    b = backend_for(lm, model_copy(lm))
    b.set_pose(first_case.poses[0].values_rad)
    real_body = b._bodies["Iphalanx3"]

    class BrokenBody:
        def findStationLocationInGround(self, state, v):
            raise RuntimeError("SimTK Exception thrown: stage too low")

        def expressVectorInGround(self, state, v):
            raise RuntimeError("SimTK Exception thrown: stage too low")

    b._bodies["Iphalanx3"] = BrokenBody()
    try:
        for call in (lambda: b.point_in_ground("Iphalanx3", CONTACT),
                     lambda: b.vector_to_ground("Iphalanx3", (1, 0, 0))):
            with pytest.raises(GripLabError) as e:
                call()
            assert e.value.reason is Reason.ASSEMBLY_MISMATCH and "stage too low" in str(e.value)
    finally:
        b._bodies["Iphalanx3"] = real_body


def test_point_queries_re_realise_an_invalidated_state(lm, first_case):
    b = backend_for(lm, model_copy(lm))
    b.set_pose(first_case.poses[0].values_rad)
    p = b.point_in_ground("Iphalanx3", CONTACT)
    v = b.vector_to_ground("Iphalanx3", (1, 0, 0))
    b._state.setQ(b._state.getQ())       # external write: the state drops below Position
    assert b.point_in_ground("Iphalanx3", CONTACT).tolist() == p.tolist()
    b._state.setQ(b._state.getQ())
    assert b.vector_to_ground("Iphalanx3", (1, 0, 0)).tolist() == v.tolist()


def test_locked_coordinate_rule_on_copy(lm, first_case):   # G2.5
    model = model_copy(lm)
    model.finalizeFromProperties()   # else the copy's coordinate set is not its own yet
    model.updCoordinateSet().get("thumb_flex").set_locked(True)   # locked at its default, 0
    b = backend_for(lm, model)
    assert not lm.model.getCoordinateSet().get("thumb_flex").getLocked(lm.state)   # shared model untouched
    assert "thumb_flex" in b.independent_coordinates()          # still an independent DOF
    pose = first_case.poses[0].values_rad
    assert pose["thumb_flex"] == 0.0
    b.set_pose(pose)                                             # same value: accepted
    b.set_pose(dict(pose, thumb_flex=5e-7))                      # within 1e-6 rad: accepted
    held = b.current_pose()
    assert held["thumb_flex"] == 0.0
    with pytest.raises(GripLabError) as e:
        b.set_pose(dict(pose, thumb_flex=0.1))
    assert e.value.reason is Reason.UNSUPPORTED_SCOPE and e.value.field == "thumb_flex"
    assert b.current_pose() == held
    with pytest.raises(GripLabError) as e:                       # also when perturbing it
        b.point_jacobian("thumb", (0, 0, 0), ["thumb_flex"], 1e-5)
    assert e.value.reason is Reason.UNSUPPORTED_SCOPE


def test_raw_assembly_exception_is_classified(lm, first_case):
    b = backend_for(lm, model_copy(lm))
    held = b.set_pose(first_case.poses[0].values_rad)
    real_model = b._model

    class Exploding:
        def __getattr__(self, name):
            return getattr(real_model, name)

        def assemble(self, state):
            raise RuntimeError("SimTK Exception thrown: Failed to assemble")

    b._model = Exploding()
    with pytest.raises(GripLabError) as e:
        b.set_pose(dict(first_case.poses[0].values_rad, PIP_flex=0.3))
    b._model = real_model
    assert e.value.reason is Reason.ASSEMBLY_MISMATCH and "Failed to assemble" in str(e.value)
    assert b.current_pose() == held


def test_construction_sets_assembly_accuracy(lm, backend):
    assert lm.model.get_assembly_accuracy() == 1e-12


def test_save_and_restore_state_is_bit_exact_including_dependent_coordinates(backend, first_case):
    pose = first_case.poses[0].values_rad
    held = backend.set_pose(pose)
    saved = backend.save_state()
    q0 = _q(backend)
    moved = backend.set_pose(dict(pose, PIP_flex=0.2, flexion=0.3))  # drags the dependent coordinates
    assert _q(backend) != q0 and moved != held
    backend.restore_state(saved)
    assert _q(backend) == q0 and backend.current_pose() == held
    backend.restore_state(saved)  # the saved copy can be restored again
    assert _q(backend) == q0
