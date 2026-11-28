import dataclasses
import math
import pickle

import pytest

from griplab.core.states import (
    Check,
    Execution,
    Feasibility,
    GripLabError,
    Outcome,
    Reason,
    Source,
)
from griplab.core.units import to_m, to_m_per_s, to_rad


def test_deg_to_rad_and_mm_to_m():
    assert to_rad(45.0, "deg") == pytest.approx(math.pi / 4, abs=1e-15)
    assert to_rad(0.5, "rad") == 0.5
    assert to_m(20.0, "mm") == pytest.approx(0.020)
    assert to_m(0.02, "m") == 0.02


def test_unknown_unit_raises_reason():
    with pytest.raises(GripLabError) as e:
        to_rad(1.0, "grad")
    assert e.value.reason is Reason.UNIT_UNKNOWN
    with pytest.raises(GripLabError) as e:
        to_m(1.0, "cm")
    assert e.value.reason is Reason.UNIT_UNKNOWN


def test_enum_values_are_contract_strings():
    assert Execution.NOT_RUN == "not_run" and Outcome.NOT_APPLICABLE == "not_applicable"
    assert Source.SYNTHETIC_FIXTURE == "synthetic_fixture" and Reason.ZERO_LEVERAGE == "zero_leverage"


def test_state_enum_members():
    assert [m.value for m in Execution] == ["not_run", "running", "completed", "failed"]
    assert [m.value for m in Outcome] == ["pass", "fail", "unassessed", "not_applicable"]
    assert [m.value for m in Feasibility] == ["unassessed", "feasible", "infeasible", "not_applicable"]
    assert [m.value for m in Source] == ["computed", "reference", "synthetic_fixture"]


def test_reason_members_exact_and_lowercase_values():
    expected = (
        "INVALID_INPUT MISSING_FIELD NON_FINITE UNIT_UNKNOWN FRAME_UNSUPPORTED MODEL_NOT_FOUND "
        "MODEL_PARSE_ERROR MODEL_HASH_MISMATCH OPENSIM_VERSION_MISMATCH BODY_NOT_FOUND "
        "COORDINATE_NOT_FOUND DEPENDENT_COORDINATE ASSEMBLY_MISMATCH STEP_CHECK_FAILED "
        "LOAD_UNKNOWN ASSISTANCE_UNRESOLVED SAME_BODY COINCIDENT_ENDPOINTS NO_TRANSMISSION "
        "ZERO_LEVERAGE NON_TARGET_TORQUE FORCE_DIRECTION_CHANGE DIRECTION_NOT_ALLOWED "
        "FORCE_LIMIT_EXCEEDED LENGTH_OUT_OF_RANGE STROKE_EXCEEDED SPEED_EXCEEDED RESIDUAL_EXCEEDS_TOLERANCE "
        "LIMIT_UNKNOWN SINGLE_POSE NOT_TIMED NOT_MODELLED RANK_DEFICIENT UNDER_ACTUATED "
        "OVER_ACTUATED NON_UNIQUE APPROXIMATE_ONLY SOLVER_FAILED UNSUPPORTED_SCOPE OUTPUT_EXISTS "
        "REFERENCE_MISMATCH CANCELLED INTERNAL_INCONSISTENCY"
    ).split()
    assert [m.name for m in Reason] == expected
    assert all(m.value == m.name.lower() for m in Reason)


def test_check_defaults_and_frozen():
    c = Check("residual", Outcome.UNASSESSED, reason=Reason.LIMIT_UNKNOWN)
    assert c.value is None and c.threshold is None and c.unit is None and c.message is None
    with pytest.raises(dataclasses.FrozenInstanceError):
        c.name = "x"  # type: ignore[misc]


def test_griplab_error_carries_reason_and_field():
    err = GripLabError(Reason.MISSING_FIELD, "pose.mcp missing", field="pose.mcp")
    assert err.reason is Reason.MISSING_FIELD and err.field == "pose.mcp"
    assert "pose.mcp missing" in str(err)
    assert GripLabError(Reason.INVALID_INPUT, "bad").field is None


def test_griplab_error_round_trips_through_pickle():
    err = GripLabError(Reason.MISSING_FIELD, "pose.mcp missing", field="pose.mcp")
    back = pickle.loads(pickle.dumps(err))
    assert isinstance(back, GripLabError)
    assert back.reason is Reason.MISSING_FIELD and back.field == "pose.mcp"
    assert str(back) == "pose.mcp missing"
    none_field = pickle.loads(pickle.dumps(GripLabError(Reason.INVALID_INPUT, "bad")))
    assert none_field.field is None and str(none_field) == "bad"


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
@pytest.mark.parametrize(
    "fn,unit",
    [(to_rad, "deg"), (to_rad, "rad"), (to_m, "mm"), (to_m, "m"), (to_m_per_s, "mm/s"), (to_m_per_s, "m/s")],
)
def test_non_finite_values_rejected(fn, unit, bad):
    with pytest.raises(GripLabError) as e:
        fn(bad, unit)
    assert e.value.reason is Reason.NON_FINITE
    assert str(bad) in str(e.value)


def test_to_m_per_s_converts_like_to_m():
    assert to_m_per_s(0.02, "m/s") == 0.02
    assert to_m_per_s(9, "mm/s") == 0.009  # exactly; 9 * 1e-3 would give 0.009000000000000001
    assert to_m_per_s(12.5, "mm/s") == to_m(12.5, "mm")


@pytest.mark.parametrize("unit", ["km/h", "mm", "", "M/S", None])
def test_to_m_per_s_unknown_unit(unit):
    with pytest.raises(GripLabError) as e:
        to_m_per_s(1.0, unit)
    assert e.value.reason is Reason.UNIT_UNKNOWN
