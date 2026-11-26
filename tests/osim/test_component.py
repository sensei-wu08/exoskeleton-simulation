"""OpenSim PointToPointActuator cross-check of griplab's actuator maths, and the preview export
(G6.1-G6.6). Every test builds its own actuated copy; the session model is never changed."""
import dataclasses
import math
from pathlib import Path

import numpy as np
import pytest
from fixtures.seeds import COORDS3, MCP_DORSAL, seed_candidate

from griplab.core.actuator import actuator_geometry
from griplab.core.case import Tolerances
from griplab.core.states import GripLabError, Reason
from griplab.osim.component import (
    ACTUATOR_NAME,
    P2P_PUSH_SIGN,
    _control_index,
    _speed_index_map,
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
    # finite-difference/solver noise varies with the numpy build; 1e-9 is the transmission noise floor (see docs/reproducibility-notes.md)
    assert raw_zero == pytest.approx([0, 0, 0], abs=1e-9)
    assert tau_pos == pytest.approx(P2P_PUSH_SIGN * R, abs=1e-7)
    # control x optimal_force: 2.5 scales the effect by 2.5
    assert component_generalized_forces(m, s, pose, 2.5, COORDS3) == pytest.approx(
        2.5 * tau_pos, abs=1e-9
    )
    # zero control is a real zero, also as a difference
    # finite-difference/solver noise varies with the numpy build; 1e-9 is the transmission noise floor (see docs/reproducibility-notes.md)
    assert component_generalized_forces(m, s, pose, 0.0, COORDS3) == pytest.approx(
        [0, 0, 0], abs=1e-9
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
    # finite-difference/solver noise varies with the numpy build; 1e-9 is the transmission noise floor (see docs/reproducibility-notes.md)
    assert tau_neg == pytest.approx(-tau_pos, abs=1e-9)


def test_record_values_expose_applied_force(actuated, pose):  # G0.5 "both endpoint forces"
    m, s = actuated
    for control in (1.0, -1.0, 2.5, 0.0):
        f = actuator_record_force(m, s, pose, control)
        # finite-difference/solver noise varies with the numpy build; 1e-9 is the transmission noise floor (see docs/reproducibility-notes.md)
        assert f == pytest.approx(control * 1.0, abs=1e-9)  # signed; optimal_force = 1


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


# --- review minors --------------------------------------------------------------------------

DEPENDENT = "rotaxis_auxprfem_r3"  # a constrained coordinate on this model (see test_backend.py)


def test_audit_indices(actuated):
    # The audit's numbers: control 25 of 26, u-indices 11/12/13.
    m, s = actuated
    assert m.getNumControls() == 26
    assert _control_index(m) == 25
    assert _speed_index_map(m, s, COORDS3) == {"MCP2_flex": 11, "PIP_flex": 12, "DIP_flex": 13}


def test_dependent_coordinate_rejected(actuated, pose):
    m, s = actuated
    with pytest.raises(GripLabError) as ei:
        component_generalized_forces(m, s, {**pose, DEPENDENT: 0.0}, 1.0, COORDS3)
    assert ei.value.reason is Reason.DEPENDENT_COORDINATE
    with pytest.raises(GripLabError) as ei:
        component_generalized_forces(m, s, pose, 1.0, [*COORDS3, DEPENDENT])
    assert ei.value.reason is Reason.DEPENDENT_COORDINATE


def test_unknown_pose_key_rejected(actuated, pose):
    m, s = actuated
    with pytest.raises(GripLabError) as ei:
        component_generalized_forces(m, s, {**pose, "PIP_flx": 0.1}, 1.0, COORDS3)
    assert ei.value.reason is Reason.COORDINATE_NOT_FOUND
    assert "PIP_flex" in str(ei.value)  # suggestion


def test_same_body_rejected(lm):
    cand = dataclasses.replace(
        seed_candidate, b=dataclasses.replace(seed_candidate.b, body="Iphalanx1")
    )
    with pytest.raises(GripLabError) as ei:
        build_actuated_model(lm, cand)
    assert ei.value.reason is Reason.SAME_BODY


@pytest.mark.parametrize("end", ["a", "b"])
def test_ground_endpoint_unsupported(lm, end):
    att = getattr(seed_candidate, end)
    cand = dataclasses.replace(seed_candidate, **{end: dataclasses.replace(att, body="ground")})
    with pytest.raises(GripLabError) as ei:
        build_actuated_model(lm, cand)
    assert ei.value.reason is Reason.UNSUPPORTED_SCOPE
    assert "ground endpoints are not supported by the OpenSim cross-check" in str(ei.value)


def test_locked_coordinate(actuated, pose):
    # The real model has no locked coordinate on this path, so lock PIP_flex on the private copy.
    m, s = actuated
    tau = component_generalized_forces(m, s, pose, 1.0, COORDS3)
    pip = m.getCoordinateSet().get("PIP_flex")
    pip.setLocked(s, True)
    assert pip.getLocked(s)
    # the held value is accepted and gives the same answer
    # finite-difference/solver noise varies with the numpy build; 1e-9 is the transmission noise floor (see docs/reproducibility-notes.md)
    assert component_generalized_forces(m, s, pose, 1.0, COORDS3) == pytest.approx(tau, abs=1e-9)
    moved = {**pose, "PIP_flex": pose["PIP_flex"] + 0.1}
    with pytest.raises(GripLabError) as ei:
        component_generalized_forces(m, s, moved, 1.0, COORDS3)
    assert ei.value.reason is Reason.UNSUPPORTED_SCOPE


def test_preview_refuses_to_overwrite(tmp_path, lm, actuated):
    m, _ = actuated
    out = tmp_path / "prev"
    out.mkdir()
    (out / "PREVIEW_README.txt").write_text("mine", encoding="utf-8")
    with pytest.raises(GripLabError) as ei:
        export_preview(m, out, _provenance(lm))
    assert ei.value.reason is Reason.OUTPUT_EXISTS
    assert sorted(p.name for p in out.iterdir()) == ["PREVIEW_README.txt"]
    assert (out / "PREVIEW_README.txt").read_text(encoding="utf-8") == "mine"


@pytest.mark.parametrize("existing_dir", [False, True])
def test_preview_failed_readme_leaves_no_files(tmp_path, lm, actuated, monkeypatch, existing_dir):
    m, _ = actuated
    out = tmp_path / "prev"
    if existing_dir:
        out.mkdir()

    def boom(self, *a, **k):
        raise OSError("disk full")

    monkeypatch.setattr(Path, "write_text", boom)
    with pytest.raises(GripLabError) as ei:
        export_preview(m, out, _provenance(lm))
    monkeypatch.undo()
    assert ei.value.reason is Reason.INVALID_INPUT
    if existing_dir:
        assert list(out.iterdir()) == []  # the caller's folder stays, empty
    else:
        assert not out.exists()  # the folder this call made is removed again


@pytest.mark.parametrize("name", [".preview.osim.tmp", ".PREVIEW_README.txt.tmp"])
def test_preview_refuses_existing_temp_names(tmp_path, lm, actuated, name):
    # The rollback deletes the temp names, so a file already there must never be touched.
    m, _ = actuated
    out = tmp_path / "prev"
    out.mkdir()
    (out / name).write_text("not mine", encoding="utf-8")
    with pytest.raises(GripLabError) as ei:
        export_preview(m, out, _provenance(lm))
    assert ei.value.reason is Reason.OUTPUT_EXISTS
    assert [p.name for p in out.iterdir()] == [name]
    assert (out / name).read_text(encoding="utf-8") == "not mine"


def test_preview_target_appearing_mid_write_is_not_overwritten(tmp_path, lm, actuated, monkeypatch):
    # preview.osim appears after the first check (here: while the README is written). The
    # re-check before the rename refuses, and only this call's own temp files are removed.
    m, _ = actuated
    out = tmp_path / "prev"
    out.mkdir()
    real_write_text = Path.write_text

    def racing_write_text(self, *a, **k):
        if self.name == ".PREVIEW_README.txt.tmp":
            real_write_text(out / "preview.osim", "someone else's", encoding="utf-8")
        return real_write_text(self, *a, **k)

    monkeypatch.setattr(Path, "write_text", racing_write_text)
    with pytest.raises(GripLabError) as ei:
        export_preview(m, out, _provenance(lm))
    monkeypatch.undo()
    assert ei.value.reason is Reason.OUTPUT_EXISTS
    assert [p.name for p in out.iterdir()] == ["preview.osim"]
    assert (out / "preview.osim").read_text(encoding="utf-8") == "someone else's"


class _FailingPrint:
    """Forwards to the real model, but printToXML reports failure without writing."""

    def __init__(self, model):
        self._model = model

    def __getattr__(self, name):
        return getattr(self._model, name)

    def printToXML(self, path):
        return False


@pytest.mark.parametrize("existing_dir", [False, True])
def test_preview_failed_model_write_leaves_no_files(tmp_path, lm, actuated, existing_dir):
    m, _ = actuated
    out = tmp_path / "prev"
    if existing_dir:
        out.mkdir()
    with pytest.raises(GripLabError) as ei:
        export_preview(_FailingPrint(m), out, _provenance(lm))
    assert ei.value.reason is Reason.INVALID_INPUT
    if existing_dir:
        assert list(out.iterdir()) == []
    else:
        assert not out.exists()


class _PartialPrint(_FailingPrint):
    """printToXML writes a truncated temp file, then reports failure."""

    def printToXML(self, path):
        Path(path).write_text("<OpenSimDocument partial", encoding="utf-8")
        return False


@pytest.mark.parametrize("existing_dir", [False, True])
def test_preview_partial_model_write_leaves_no_files(tmp_path, lm, actuated, existing_dir):
    m, _ = actuated
    out = tmp_path / "prev"
    if existing_dir:
        out.mkdir()
    with pytest.raises(GripLabError) as ei:
        export_preview(_PartialPrint(m), out, _provenance(lm))
    assert ei.value.reason is Reason.INVALID_INPUT
    if existing_dir:
        assert list(out.iterdir()) == []
    else:
        assert not out.exists()


def test_preview_readme_appearing_after_model_rename(tmp_path, lm, actuated, monkeypatch):
    # PREVIEW_README.txt appears after preview.osim is in place, just before the second rename.
    import griplab.osim.component as component

    m, _ = actuated
    out = tmp_path / "prev"
    out.mkdir()
    real_replace = component.os.replace

    def racing_replace(src, dst):
        real_replace(src, dst)
        if Path(dst).name == "preview.osim":
            (out / "PREVIEW_README.txt").write_text("someone else's", encoding="utf-8")

    monkeypatch.setattr(component.os, "replace", racing_replace)
    with pytest.raises(GripLabError) as ei:
        export_preview(m, out, _provenance(lm))
    monkeypatch.undo()
    assert ei.value.reason is Reason.OUTPUT_EXISTS
    assert (out / "PREVIEW_README.txt").read_text(encoding="utf-8") == "someone else's"
    # this call's preview.osim and both temp files are gone
    assert [p.name for p in out.iterdir()] == ["PREVIEW_README.txt"]


@pytest.mark.parametrize("prov", [None, "sha", ["source_model_sha256"]])
def test_preview_non_mapping_provenance(tmp_path, actuated, prov):
    m, _ = actuated
    with pytest.raises(GripLabError) as ei:
        export_preview(m, tmp_path / "p", prov)
    assert ei.value.reason is Reason.INVALID_INPUT
    assert not (tmp_path / "p").exists()
