"""griplab.osim.audit: the machine-readable model audit (G1.4)."""
import json
import math

import pytest

from griplab.osim.audit import audit_model, suitability
from griplab.osim.model import load_model

COORD_KEYS = {"name", "motion_type", "locked", "dependent"}


@pytest.fixture(scope="module")
def wrist_audit(lm):
    """One audit of the shared model for the read-only tests; None when the gate fails them."""
    return None if lm is None else audit_model(lm)


# --- the audit of the wrist model ----------------------------------------------------------------
@pytest.mark.opensim
def test_audit_wrist_model(wrist_audit):
    a = wrist_audit
    pip = next(j for j in a["joints"] if j["name"] == "PIP")
    assert (pip["parent_body"], pip["child_body"], pip["coordinates"]) == ("Iphalanx1", "Iphalanx2", ["PIP_flex"])
    dep = {c["name"] for c in a["coordinates"] if c["dependent"]}
    assert dep == {"rotaxis_auxprfem_r3", "auxprfem-auxprrud_coord", "auxprrud_auxdrfem_r3", "auxdrfem_auxdrrud_r1"}
    assert len(a["constraints"]) == 4 and len(a["forces"]) == 25
    assert all(b["mass_kg"] == 0 and b["inertia_zero"] for b in a["bodies"])
    assert a["suitability"]["dynamics"].startswith("unsupported")
    json.dumps(a, allow_nan=False)  # serialisable, no NaN


# --- more checks on the real model --------------------------------------------------------------
@pytest.mark.opensim
def test_audit_top_level_and_counts(lm, wrist_audit):
    a = wrist_audit
    assert set(a) == {
        "model_name", "sha256", "opensim_version", "bodies", "joints", "coordinates", "frames",
        "constraints", "forces", "markers", "warnings", "suitability",
    }
    assert a["model_name"] == "Wrist_Model" and a["sha256"] == lm.sha256
    assert a["opensim_version"] == lm.opensim_version
    assert len(a["bodies"]) == 28 and len(a["coordinates"]) == 14
    assert a["markers"] == []
    assert set(a["suitability"]) == {"static_external_load", "dynamics"}
    assert a["suitability"]["static_external_load"] == "supported"


@pytest.mark.opensim
def test_every_coordinate_has_the_listed_keys(wrist_audit):
    a = wrist_audit
    for c in a["coordinates"]:
        assert COORD_KEYS <= set(c), c
        assert isinstance(c["locked"], bool) and isinstance(c["dependent"], bool)
        if c["motion_type"] == "rotational":
            assert len(c["range_deg"]) == 2 and "default_deg" in c
        else:
            assert c["motion_type"] == "translational" and "range_m" in c and "default_m" in c


@pytest.mark.opensim
def test_coordinate_ranges_are_in_degrees(lm, wrist_audit):
    a = wrist_audit
    pip = next(c for c in a["coordinates"] if c["name"] == "PIP_flex")
    coord = lm.model.getCoordinateSet().get("PIP_flex")
    assert pip["range_deg"] == pytest.approx([math.degrees(coord.getRangeMin()), math.degrees(coord.getRangeMax())])
    assert pip["range_deg"][1] > 3.2  # radians would be at most ~3.2: this is degrees (PIP range is ~100 deg)


@pytest.mark.opensim
def test_frames_listed_with_base_bodies(lm, wrist_audit):
    a = wrist_audit
    assert a["frames"]
    assert len(a["frames"]) == len(list(lm.model.getFrameList()))
    for f in a["frames"]:
        assert {"name", "type", "base_body"} <= set(f)
        assert f["name"] and f["type"]
    body_names = {b["name"] for b in a["bodies"]} | {"ground"}
    assert all(f["base_body"] in body_names for f in a["frames"])


@pytest.mark.opensim
def test_audit_json_round_trip_has_no_nan(wrist_audit):
    a = wrist_audit
    text = json.dumps(a, allow_nan=False)
    assert json.loads(text) == a


@pytest.mark.opensim
def test_warnings_include_load_warnings(lm, wrist_audit):
    a = wrist_audit
    assert a["warnings"][: len(lm.warnings)] == list(lm.warnings)
    assert all(isinstance(w, str) for w in a["warnings"])


@pytest.mark.opensim
def test_markers_listed(model_path):
    import opensim as osim

    fresh = load_model(model_path, None)  # own copy: the session `lm` must stay unchanged
    fresh.model.addMarker(osim.Marker("tip", fresh.model.getBodySet().get("Iphalanx2"), osim.Vec3(0, -0.01, 0)))
    fresh.state = fresh.model.initSystem()
    markers = audit_model(fresh)["markers"]
    assert markers == [{"name": "tip", "body": "Iphalanx2", "location_m": pytest.approx([0.0, -0.01, 0.0])}]


# --- pure suitability logic (no OpenSim) --------------------------------------------------------
def _body(mass, zero):
    return {"name": "b", "mass_kg": mass, "inertia_zero": zero}


def _coord(dependent):
    return {"name": "c", "dependent": dependent}


def test_suitability_all_zero_dynamics_unsupported():
    s = suitability([_body(0.0, True), _body(0.0, True)], [_coord(False)])
    assert s == {"static_external_load": "supported", "dynamics": "unsupported: all masses/inertias zero"}


def test_suitability_nonzero_mass_or_inertia_supports_dynamics():
    assert suitability([_body(0.0, True), _body(0.1, True)], [_coord(False)])["dynamics"] == "supported"
    assert suitability([_body(0.0, False)], [_coord(False)])["dynamics"] == "supported"


def test_suitability_unknown_mass_is_unassessed_not_supported():
    s = suitability([_body(None, True)], [_coord(False)])
    assert s["dynamics"] == "unassessed: mass/inertia unknown for b"


def test_suitability_unknown_inertia_is_unassessed_and_names_bodies():
    bodies = [
        {"name": "p1", "mass_kg": 0.1, "inertia_zero": None},
        {"name": "p2", "mass_kg": None, "inertia_zero": True},
        {"name": "p3", "mass_kg": 0.1, "inertia_zero": False},
    ]
    s = suitability(bodies, [_coord(False)])
    assert s["dynamics"] == "unassessed: mass/inertia unknown for p1, p2"


def test_suitability_unknown_mass_with_other_known_nonzero_body_still_unassessed():
    bodies = [_body(0.5, False), {"name": "x", "mass_kg": None, "inertia_zero": False}]
    assert suitability(bodies, [_coord(False)])["dynamics"] == "unassessed: mass/inertia unknown for x"


def test_suitability_needs_an_independent_coordinate():
    assert suitability([_body(0.0, True)], [_coord(True)])["static_external_load"].startswith("unsupported")
    assert suitability([_body(0.0, True)], [])["static_external_load"].startswith("unsupported")


class _V:
    def __init__(self, *xs):
        self._xs = xs

    def get(self, i):
        return self._xs[i]


class _FakeBody:
    def __init__(self, mass, moments, products):
        self._m, self._mo, self._p = mass, moments, products

    def getName(self):
        return "fake"

    def getMass(self):
        return self._m

    def getInertia(self):
        outer = self

        class _I:
            def getMoments(self):
                return _V(*outer._mo)

            def getProducts(self):
                return _V(*outer._p)

        return _I()


def test_body_entry_non_finite_inertia_is_unknown_not_false():
    from griplab.osim.audit import _body_entry

    e = _body_entry(_FakeBody(0.0, (0.0, float("nan"), 0.0), (0.0, 0.0, 0.0)))
    assert e["inertia_zero"] is None
    assert _body_entry(_FakeBody(0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)))["inertia_zero"] is True
    assert _body_entry(_FakeBody(0.0, (1.0, 0.0, 0.0), (0.0, 0.0, 0.0)))["inertia_zero"] is False
