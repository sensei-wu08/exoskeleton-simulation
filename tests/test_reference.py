"""Reference record, applicability and comparison (G3.3, G11.3). No OpenSim needed."""
import dataclasses
import json
import re
from dataclasses import replace
from hashlib import sha256

import pytest

from griplab import REPO_ROOT
from griplab.core.demand import Demand
from griplab.core.states import Check, GripLabError, Outcome, Reason, Source
from griplab.reference import (
    compare_to_reference,
    load_reference,
    reference_applies,
    reference_not_applicable_check,
)

REF_DIR = REPO_ROOT / "reference" / "first-case"
HOLDING = (0.07387905298639197, 0.05419663648975614, 0.023025192585901518)


def _demand(holding, order=("MCP2_flex", "PIP_flex", "DIP_flex")) -> Demand:
    return Demand(
        force_frame="ground", coordinate_order=tuple(order),
        holding_Nm=None if holding is None else tuple(holding),
        target_coordinates=("PIP_flex",), assistance_Nm=(None,), contact_point_ground_m=None,
        force_ground_N=None, jacobian_m_per_rad=None,
        step_check=Check("derivative_step", Outcome.PASS), reason=None, assumptions={},
    )


def _pose_with(case, **deg):
    p = case.poses[0]
    return replace(p, source_values={**p.source_values, **deg})


def test_reference_loads_as_reference_source():
    r = load_reference()
    assert r.source is Source.REFERENCE
    assert r.holding_Nm == (0.07387905298639197, 0.05419663648975614, 0.023025192585901518)
    assert r.case_id == "wrist-pip-static-001"
    assert r.coordinate_order == ("MCP2_flex", "PIP_flex", "DIP_flex")
    assert r.load_body == "Iphalanx3"
    assert r.force_ground_N == (0.0, -1.0, 0.0)
    assert r.pose_deg["PIP_flex"] == 45.0
    assert r.status.startswith("PROVISIONAL")


def test_reference_record_is_frozen():
    r = load_reference()
    with pytest.raises(dataclasses.FrozenInstanceError):
        r.holding_Nm = (0.0, 0.0, 0.0)
    with pytest.raises(dataclasses.FrozenInstanceError):
        r.source = Source.COMPUTED


def test_file_sha256_is_hash_of_file_bytes_and_matches_manifest():
    r = load_reference()
    assert re.fullmatch(r"[0-9a-f]{64}", r.file_sha256)
    assert r.file_sha256 == sha256((REF_DIR / "first_case_results.json").read_bytes()).hexdigest()
    manifest = json.loads((REF_DIR / "wrist-model-manifest.json").read_text())
    expected = {a["filename"]: a["sha256"] for a in manifest["artifacts"]}
    assert r.file_sha256 == expected["first_case_results.json"]


def test_load_reference_rejects_malformed_file(tmp_path):
    good = json.loads((REF_DIR / "first_case_results.json").read_text())
    missing = {k: v for k, v in good.items() if k != "holding_torques_Nm"}
    p = tmp_path / "r.json"
    p.write_text(json.dumps(missing))
    with pytest.raises(GripLabError) as e:
        load_reference(p)
    assert e.value.reason is Reason.MISSING_FIELD and e.value.field == "holding_torques_Nm"
    p.write_text(json.dumps({**good, "holding_torques_Nm": [1.0, 2.0]}))
    with pytest.raises(GripLabError) as e:
        load_reference(p)
    assert e.value.reason is Reason.INVALID_INPUT
    p.write_text("{not json")
    with pytest.raises(GripLabError):
        load_reference(p)
    with pytest.raises(GripLabError):
        load_reference(tmp_path / "absent.json")


def test_reference_applies_to_first_case(first_case):
    r = load_reference()
    assert reference_applies(first_case, first_case.poses[0], r, Source.COMPUTED) is True


def test_other_pose_not_applicable(first_case):
    r = load_reference()
    other = _pose_with(first_case, PIP_flex=50.0)
    assert reference_applies(first_case, other, r, Source.COMPUTED) is False
    chk = reference_not_applicable_check()
    assert chk.name == "reference_regression" and chk.outcome is Outcome.NOT_APPLICABLE
    assert chk.value is None
    assert chk.reason is Reason.UNSUPPORTED_SCOPE


def test_analytic_backend_never_compared(first_case):
    r = load_reference()
    assert reference_applies(first_case, first_case.poses[0], r, Source.SYNTHETIC_FIXTURE) is False
    assert reference_applies(first_case, first_case.poses[0], r, Source.REFERENCE) is False


def test_non_deg_pose_unit_does_not_apply(first_case):
    r = load_reference()
    pose = replace(first_case.poses[0], source_unit="rad")
    assert reference_applies(first_case, pose, r, Source.COMPUTED) is False


@pytest.mark.parametrize(
    "mutate",
    [
        lambda c: replace(c, load=replace(c.load, body="Iphalanx2")),
        lambda c: replace(c, load=replace(c.load, point_local_m=(0.001614, -0.023009, 0.00497))),
        lambda c: replace(c, load=replace(c.load, force_N=(0.0, -2.0, 0.0))),
        lambda c: replace(c, load=replace(c.load, force_frame="Iphalanx3")),
        lambda c: replace(c, load=None),
        lambda c: replace(c, scope=replace(c.scope, demand_coordinates=("PIP_flex", "MCP2_flex", "DIP_flex"))),
        lambda c: replace(c, scope=replace(c.scope, demand_coordinates=("MCP2_flex", "PIP_flex"))),
    ],
)
def test_other_load_or_scope_does_not_apply(first_case, mutate):
    r = load_reference()
    assert reference_applies(mutate(first_case), first_case.poses[0], r, Source.COMPUTED) is False


def test_missing_pose_coordinate_does_not_apply(first_case):
    r = load_reference()
    p = first_case.poses[0]
    short = replace(p, source_values={k: v for k, v in p.source_values.items() if k != "thumb_flex"})
    assert reference_applies(first_case, short, r, Source.COMPUTED) is False


def test_compare_pass_and_value_is_max_abs_diff():
    r = load_reference()
    chk = compare_to_reference(_demand(r.holding_Nm), r)
    assert chk.name == "reference_regression"
    assert chk.outcome is Outcome.PASS and chk.value == 0.0 and chk.threshold == 1e-9
    off = (HOLDING[0] + 1e-10, HOLDING[1] - 5e-10, HOLDING[2])
    chk = compare_to_reference(_demand(off), r)
    assert chk.outcome is Outcome.PASS
    assert chk.value == pytest.approx(5e-10, abs=1e-15)


def test_compare_fail_on_perturbed_demand():
    r = load_reference()
    bad = (HOLDING[0], HOLDING[1] + 1e-6, HOLDING[2])
    chk = compare_to_reference(_demand(bad), r)
    assert chk.outcome is Outcome.FAIL and chk.reason is Reason.REFERENCE_MISMATCH
    assert chk.value == pytest.approx(1e-6, abs=1e-12) and chk.value > chk.threshold
    assert compare_to_reference(_demand(bad), r, abs_tol=1e-5).outcome is Outcome.PASS


def test_compare_not_applicable_never_crashes():
    r = load_reference()
    chk = compare_to_reference(_demand(None), r)
    assert chk.outcome is Outcome.NOT_APPLICABLE and chk.reason is Reason.LOAD_UNKNOWN
    assert chk.value is None
    chk = compare_to_reference(_demand(HOLDING, order=("PIP_flex", "MCP2_flex", "DIP_flex")), r)
    assert chk.outcome is Outcome.NOT_APPLICABLE and chk.reason is Reason.UNSUPPORTED_SCOPE
    chk = compare_to_reference(_demand(HOLDING[:2], order=("MCP2_flex", "PIP_flex")), r)
    assert chk.outcome is Outcome.NOT_APPLICABLE and chk.value is None


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_compare_non_finite_holding_fails_without_nan(bad):
    r = load_reference()
    chk = compare_to_reference(_demand((HOLDING[0], bad, HOLDING[2])), r)
    assert chk.outcome is Outcome.FAIL and chk.reason is Reason.NON_FINITE
    assert chk.value is None and chk.threshold is None


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), -1e-9, True, None, "1e-9"])
def test_compare_rejects_bad_abs_tol(bad):
    r = load_reference()
    with pytest.raises(ValueError):
        compare_to_reference(_demand(r.holding_Nm), r, abs_tol=bad)


def test_compare_abs_tol_zero_is_allowed():
    r = load_reference()
    assert compare_to_reference(_demand(r.holding_Nm), r, abs_tol=0.0).outcome is Outcome.PASS
