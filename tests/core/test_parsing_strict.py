"""The strictly typed core modules: parsing, backend helpers and feasibility edges (AC-1 to AC-3)."""

import math
import tomllib
from pathlib import Path

import numpy as np
import pytest

from griplab.core.backend import unknown_name_error, vec3_arg
from griplab.core.case import Hardware
from griplab.core.feasibility import (
    check_force_limit,
    check_length_range,
    check_residual,
    check_speed,
    check_stroke,
    rating,
)
from griplab.core.parsing import as_float, as_vec3, check_unit, convert, num, obj
from griplab.core.states import GripLabError, Outcome, Reason
from griplab.core.units import to_m, to_rad

REPO_ROOT = Path(__file__).resolve().parents[2]
PROMOTED = tuple(f"src/griplab/core/{name}.py" for name in ("parsing", "feasibility", "backend"))
HW = Hardware("hw", 20.0, 10.0, 0.01, 0.07, 0.06, 0.05, "synthetic_test_only")
UNK = Reason.LOAD_UNKNOWN


def _tool_config():
    return tomllib.loads((REPO_ROOT / "pyproject.toml").read_text(encoding="utf-8"))["tool"]


def _is_positive_zero(x):
    return x == 0.0 and math.copysign(1.0, x) == 1.0


def test_ac1_the_three_modules_are_pyright_strict():
    assert set(PROMOTED) <= set(_tool_config()["pyright"]["strict"])


def test_ac2_the_three_modules_have_no_ruff_ignores():
    assert set(PROMOTED).isdisjoint(_tool_config()["ruff"]["lint"]["per-file-ignores"])


def test_ac3_obj_returns_the_same_dict():
    value = {"a": 1, "b": 2}
    assert obj(value, "p", ("a",), ("b",)) is value


@pytest.mark.parametrize(
    ("value", "path", "reason", "field", "message"),
    [
        ([], "p", Reason.INVALID_INPUT, "p", "p: expected an object"),
        ([], "", Reason.INVALID_INPUT, None, "expected an object"),
        ({"a": 1, "z": 2}, "p", Reason.INVALID_INPUT, "p.z", "p.z: unknown key 'z'"),
        ({"a": 1, 3: 2}, "", Reason.INVALID_INPUT, "3", "3: unknown key 3"),
        ({}, "p", Reason.MISSING_FIELD, "p.a", "p.a: missing required key 'a'"),
    ],
)
def test_ac3_obj_errors(value, path, reason, field, message):
    with pytest.raises(GripLabError) as err:
        obj(value, path, ("a",))
    assert (err.value.reason, err.value.field, err.value.message) == (reason, field, message)


def test_ac3_num_accepts_numbers_and_an_allowed_null():
    assert num(3, "x") == 3.0
    assert isinstance(num(3, "x"), float)
    assert num(None, "x", allow_null=True) is None


@pytest.mark.parametrize(
    ("value", "reason", "message"),
    [
        (None, Reason.NON_FINITE, "x: null is not a number"),
        (True, Reason.NON_FINITE, "x: boolean is not a number"),
        ("1", Reason.INVALID_INPUT, "x: expected a number, got str"),
        ([1], Reason.INVALID_INPUT, "x: expected a number, got list"),
        (math.inf, Reason.NON_FINITE, "x: value inf is not finite"),
        (10**400, Reason.NON_FINITE, "x: number out of range"),
    ],
)
def test_ac3_num_errors(value, reason, message):
    with pytest.raises(GripLabError) as err:
        num(value, "x")
    assert (err.value.reason, err.value.message) == (reason, message)


def test_ac3_num_uses_the_callers_nonfinite_reason():
    with pytest.raises(GripLabError) as err:
        num(math.nan, "x", nonfinite=Reason.INVALID_INPUT)
    assert err.value.reason is Reason.INVALID_INPUT


def test_ac3_convert_and_check_unit_add_the_path():
    assert convert(to_m, 5.0, "mm", "p") == 0.005
    assert check_unit(to_rad, "deg", "p") is None
    with pytest.raises(GripLabError) as err:
        check_unit(to_m, "furlong", "p.unit")
    assert (err.value.reason, err.value.field) == (Reason.UNIT_UNKNOWN, "p.unit")
    assert err.value.message.startswith("p.unit: unknown length unit 'furlong'")


def test_ac3_as_float_and_as_vec3_give_plain_floats_without_negative_zero():
    assert _is_positive_zero(as_float(-0.0))
    vec = as_vec3(np.array([-0.0, 1.5, 2.0, 9.0]))
    assert vec == (0.0, 1.5, 2.0)
    assert _is_positive_zero(vec[0])
    assert all(type(v) is float for v in vec)


def test_ac3_unknown_name_error_suggests_close_matches():
    err = unknown_name_error(Reason.BODY_NOT_FOUND, "body", "Proxph2", iter(["proxph2", "radius"]))
    assert (err.reason, err.field) == (Reason.BODY_NOT_FOUND, "Proxph2")
    assert err.message == "unknown body 'Proxph2'; did you mean 'proxph2'?"


def test_ac3_unknown_name_error_lists_known_names_when_nothing_is_close():
    err = unknown_name_error(Reason.BODY_NOT_FOUND, "body", "zzz", iter(["radius", "ulna"]))
    assert err.message == "unknown body 'zzz'; known: 'radius', 'ulna'"


def test_ac3_vec3_arg_returns_float64():
    arr = vec3_arg((1, 2, 3), "v")
    assert arr.dtype == np.float64
    assert arr.tolist() == [1.0, 2.0, 3.0]


@pytest.mark.parametrize(
    ("value", "reason", "message"),
    [
        ("abc", Reason.INVALID_INPUT, "v must be three numbers"),
        (object(), Reason.INVALID_INPUT, "v must be three numbers"),
        ([1, 2], Reason.INVALID_INPUT, "v must have exactly 3 components, got shape (2,)"),
        ([1, math.nan, 3], Reason.NON_FINITE, "v must be finite, got [1.0, nan, 3.0]"),
    ],
)
def test_ac3_vec3_arg_errors(value, reason, message):
    with pytest.raises(GripLabError) as err:
        vec3_arg(value, "v")
    assert (err.value.reason, err.value.message) == (reason, message)


def test_ac3_feasibility_normalises_negative_zero():
    assert _is_positive_zero(rating(Hardware("hw", -0.0, None, None, None, None, None, "s"), "max_push_N"))
    assert _is_positive_zero(check_force_limit(-0.0, HW, unknown_reason=UNK).value)
    assert _is_positive_zero(check_residual("q", -0.0, 1e-6, unknown_reason=UNK).value)


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_ac3_feasibility_rejects_non_finite_values(bad):
    calls = [
        lambda: check_length_range(bad, HW, unknown_reason=UNK),
        lambda: check_stroke([0.02, bad], HW, unknown_reason=None),
        lambda: check_speed(bad, HW, speed_reason=None),
        lambda: check_residual("q", bad, 1e-6, unknown_reason=UNK),
        lambda: check_residual("q", 0.0, bad, unknown_reason=UNK),
    ]
    for call in calls:
        with pytest.raises(GripLabError) as err:
            call()
        assert err.value.reason is Reason.NON_FINITE


def test_ac3_limits_are_inclusive():
    assert check_force_limit(-10.0, HW, unknown_reason=UNK).outcome is Outcome.PASS
    assert check_length_range(0.01, HW, unknown_reason=UNK).outcome is Outcome.PASS
    assert check_length_range(0.07, HW, unknown_reason=UNK).outcome is Outcome.PASS
    assert check_stroke([0.01, 0.07], HW, unknown_reason=None).outcome is Outcome.PASS
    assert check_speed(0.05, HW, speed_reason=None).outcome is Outcome.PASS
    assert check_residual("q", -1e-6, 1e-6, unknown_reason=UNK).outcome is Outcome.PASS
    assert check_residual("q", 0.0, 0.0, unknown_reason=UNK).outcome is Outcome.PASS


def test_ac3_negative_rating_and_tolerance_are_input_errors():
    bad_hw = Hardware("hw", -1.0, None, None, None, None, None, "s")
    with pytest.raises(GripLabError) as err:
        rating(bad_hw, "max_push_N")
    assert err.value.message == "max_push_N must be >= 0, got -1.0"
    with pytest.raises(GripLabError) as err:
        check_residual("q", 0.0, -1.0, unknown_reason=UNK)
    assert err.value.message == "tol_Nm must be >= 0, got -1.0"
