"""OpenSim PointToPointActuator cross-check of griplab's actuator maths, and the preview export
(G6.1-G6.6). Every test builds its own actuated copy; the session model is never changed."""
import dataclasses
import math

import numpy as np
import pytest
from fixtures.seeds import COORDS3, MCP_DORSAL, seed_candidate

from griplab.core.actuator import actuator_geometry
from griplab.core.case import Tolerances
from griplab.core.states import GripLabError, Reason
from griplab.osim.component import (
    ACTUATOR_NAME,
    P2P_PUSH_SIGN,
    actuator_record_force,
    build_actuated_model,
    component_generalized_forces,
    export_preview,
    raw_inverse_dynamics_at_control,
)
from griplab.osim.environment import sha256_of_file

pytestmark = pytest.mark.opensim


@pytest.fixture
def pose(first_case):
    return first_case.poses[0].values_rad


@pytest.fixture
def actuated(lm):
    return build_actuated_model(lm, seed_candidate)


def _provenance(lm, cand=seed_candidate):
    return {
        "source_model_path": str(lm.path),
        "source_model_sha256": lm.sha256,
        "candidate_id": cand.id,
        "candidate_source": str(cand.source),
    }


def test_push_sign_is_a_unit_sign():
    assert ACTUATOR_NAME == "griplab_actuator"
    assert P2P_PUSH_SIGN in (+1, -1)


def test_installed_actuator_sign_and_scaling(lm, actuated, fresh_backend, pose):  # G6.1 / G6.3
    m, s = actuated
    tau_pos = component_generalized_forces(m, s, pose, +1.0, COORDS3)
    raw_zero = raw_inverse_dynamics_at_control(m, s, pose, 0.0, COORDS3)  # raw, not a difference
    b = fresh_backend
    b.set_pose(pose)
    g = actuator_geometry(b, seed_candidate, COORDS3, ["PIP_flex"], Tolerances(), "ref")
    R = np.array(g.transmission_m_per_rad)
    assert R[1] == pytest.approx(0.0036351, abs=2e-7)  # pip-dorsal R_PIP at the first-case pose
    assert raw_zero == pytest.approx([0, 0, 0], abs=1e-12)
    assert tau_pos == pytest.approx(P2P_PUSH_SIGN * R, abs=1e-7)
    # control x optimal_force: 2.5 scales the effect by 2.5
    assert component_generalized_forces(m, s, pose, 2.5, COORDS3) == pytest.approx(
        2.5 * tau_pos, abs=1e-9
    )
    # zero control is a real zero, also as a difference
    assert component_generalized_forces(m, s, pose, 0.0, COORDS3) == pytest.approx(
        [0, 0, 0], abs=1e-15
    )


def test_push_sign_is_plus_one_on_pip_dorsal(actuated, fresh_backend, pose):
    # Empirical evidence behind the constant: +1 control gives +R (pip-dorsal R_PIP > 0).
    m, s = actuated
    tau = component_generalized_forces(m, s, pose, +1.0, COORDS3)
    fresh_backend.set_pose(pose)
    g = actuator_geometry(fresh_backend, seed_candidate, COORDS3, ["PIP_flex"], Tolerances(), "ref")
    assert g.transmission_m_per_rad[1] > 0
    assert tau[1] > 0
    assert P2P_PUSH_SIGN == +1


def test_negative_control_reverses(actuated, pose):  # G6.4
    m, s = actuated
    tau_pos = component_generalized_forces(m, s, pose, +1.0, COORDS3)
    tau_neg = component_generalized_forces(m, s, pose, -1.0, COORDS3)
    assert np.abs(tau_pos).max() > 1e-3
    assert tau_neg == pytest.approx(-tau_pos, abs=1e-12)


def test_record_values_expose_applied_force(actuated, pose):  # G0.5 "both endpoint forces"
    m, s = actuated
    for control in (1.0, -1.0, 2.5, 0.0):
        f = actuator_record_force(m, s, pose, control)
        assert abs(f) == pytest.approx(abs(control * 1.0), abs=1e-12)  # optimal_force = 1


def test_disabled_forces_and_single_actuator(actuated):
    m, _ = actuated
    fs = m.getForceSet()
    names = [fs.get(i).getName() for i in range(fs.getSize())]
    assert names.count(ACTUATOR_NAME) == 1
    for i in range(fs.getSize()):
        f = fs.get(i)
        assert f.get_appliesForce() is (f.getName() == ACTUATOR_NAME)


def test_source_model_unchanged_and_no_duplicate(lm, tmp_path, pose):
    before = sha256_of_file(lm.path)
    n_forces = lm.model.getForceSet().getSize()
    m, s = build_actuated_model(lm, seed_candidate)
    component_generalized_forces(m, s, pose, 1.0, COORDS3)
    export_preview(m, tmp_path / "prev", _provenance(lm))
    assert sha256_of_file(lm.path) == before == lm.sha256
    # the shared in-memory model is untouched too
    assert lm.model.getForceSet().getSize() == n_forces
    assert not lm.model.getForceSet().contains(ACTUATOR_NAME)
    # adding to an already-actuated model raises
    with pytest.raises(GripLabError) as ei:
        build_actuated_model(dataclasses.replace(lm, model=m, state=s), MCP_DORSAL)
    assert ei.value.reason is Reason.INVALID_INPUT
    assert "duplicate actuator" in str(ei.value)


def test_save_reload_reproduces_mapping(tmp_path, actuated, pose):  # G6.5
    import opensim as osim

    m, s = actuated
    tau = component_generalized_forces(m, s, pose, 1.0, COORDS3)
    path = tmp_path / "actuated.osim"
    m.printToXML(str(path))
    m2 = osim.Model(str(path))
    s2 = m2.initSystem()
    tau2 = component_generalized_forces(m2, s2, pose, 1.0, COORDS3)
    assert tau2 == pytest.approx(tau, abs=1e-9)


def test_preview_export_documents_omissions(tmp_path, lm, actuated):
    m, _ = actuated
    out = tmp_path / "preview"
    path = export_preview(m, out, _provenance(lm))
    assert path == out / "preview.osim" and path.is_file()
    assert ACTUATOR_NAME in path.read_text(encoding="utf-8")
    readme = (out / "PREVIEW_README.txt").read_text(encoding="utf-8")
    for phrase in ("ideal force element", "no CAD", "hard stops", "contact", "friction"):
        assert phrase in readme
    assert lm.sha256 in readme
    assert "synthetic_fixture" in readme and "pip-dorsal" in readme
    assert sorted(p.name for p in out.iterdir()) == ["PREVIEW_README.txt", "preview.osim"]


def test_preview_requires_provenance(tmp_path, lm, actuated):
    m, _ = actuated
    prov = _provenance(lm)
    del prov["source_model_sha256"]
    with pytest.raises(GripLabError) as ei:
        export_preview(m, tmp_path / "p", prov)
    assert ei.value.reason is Reason.MISSING_FIELD
    assert not (tmp_path / "p").exists()


def test_bad_inputs_are_griplab_errors(lm, actuated, pose):
    bad = dataclasses.replace(
        seed_candidate, a=dataclasses.replace(seed_candidate.a, body="nope")
    )
    with pytest.raises(GripLabError) as ei:
        build_actuated_model(lm, bad)
    assert ei.value.reason is Reason.BODY_NOT_FOUND
    m, s = actuated
    with pytest.raises(GripLabError) as ei:
        component_generalized_forces(m, s, pose, 1.0, ["PIP_flx"])
    assert ei.value.reason is Reason.COORDINATE_NOT_FOUND
    with pytest.raises(GripLabError) as ei:
        component_generalized_forces(m, s, pose, math.nan, COORDS3)
    assert ei.value.reason is Reason.NON_FINITE
    partial = {k: v for k, v in pose.items() if k != "PIP_flex"}
    with pytest.raises(GripLabError) as ei:
        component_generalized_forces(m, s, partial, 1.0, COORDS3)
    assert ei.value.reason is Reason.MISSING_FIELD


def test_model_without_actuator_is_rejected(lm, pose):
    import opensim as osim

    m = osim.Model(lm.model)
    s = m.initSystem()
    with pytest.raises(GripLabError) as ei:
        component_generalized_forces(m, s, pose, 1.0, COORDS3)
    assert ei.value.reason is Reason.INVALID_INPUT
