"""Pure kinematics helpers (no opensim)."""
import math

import numpy as np
import pytest

from griplab.core.kinematics import holding_torques, jacobian_columns, step_check, verify_readback
from griplab.core.states import GripLabError, Outcome, Reason


def test_jacobian_columns_rotating_point():   # ported from the old repo's test
    r, q = 0.04, 0.3
    J = jacobian_columns(lambda v: (r*math.cos(v[0]), r*math.sin(v[0]), 0.0), [q], 1e-5)
    assert J.shape == (1, 3)
    assert holding_torques(J, (0, -1, 0))[0] == pytest.approx(r*math.cos(q), abs=1e-9)
    assert holding_torques(J, (0, 0, 0)).tolist() == [0.0]
    with pytest.raises(ValueError):
        jacobian_columns(lambda v: (0, 0, 0), [q], 0)


def test_jacobian_columns_rejects_negative_step():
    with pytest.raises(ValueError):
        jacobian_columns(lambda v: (0, 0, 0), [0.1], -1e-5)


def test_jacobian_columns_two_coordinates_shape_and_values():
    J = jacobian_columns(lambda v: (2*v[0], 3*v[1], v[0]*v[1]), [1.0, 2.0], 1e-5)
    assert J.shape == (2, 3)
    assert J == pytest.approx(np.array([[2, 0, 2.0], [0, 3, 1.0]]), abs=1e-8)


def test_holding_torques_is_minus_J_times_F():
    J = np.array([[1.0, 2.0, 3.0], [0.0, 1.0, 0.0]])
    tau = holding_torques(J, (1.0, 1.0, 1.0))
    assert tau.tolist() == [-6.0, -1.0]


def test_verify_readback_raises_on_mismatch():   # G11.4, pure
    with pytest.raises(GripLabError) as e:
        verify_readback({"PIP_flex": 0.5}, {"PIP_flex": 0.4})
    assert e.value.reason is Reason.ASSEMBLY_MISMATCH and "PIP_flex" in str(e.value)


def test_verify_readback_passes_within_tol_and_lists_each_mismatch():
    verify_readback({"a": 0.5, "b": 1.0}, {"a": 0.5 + 1e-10, "b": 1.0})
    with pytest.raises(GripLabError) as e:
        verify_readback({"a": 0.5, "b": 1.0, "c": 0.0}, {"a": 0.4, "b": 1.0, "c": 0.2})
    msg = str(e.value)
    assert "a" in msg and "c" in msg and "0.4" in msg and "0.2" in msg


def test_verify_readback_missing_actual_is_mismatch():
    with pytest.raises(GripLabError) as e:
        verify_readback({"a": 0.5}, {})
    assert e.value.reason is Reason.ASSEMBLY_MISMATCH


def test_step_check_pass_name_and_value():
    fine = np.array([1.0, -2.0])
    coarse = fine + np.array([1e-7, -5e-7])
    c = step_check(fine, coarse, 1e-6, 1e-4)
    assert c.name == "derivative_step"
    assert c.outcome is Outcome.PASS
    assert c.value == pytest.approx(5e-7)


def test_step_check_fail_reports_max_abs_diff():
    fine = np.array([1.0, -2.0])
    coarse = fine + np.array([0.0, 1e-3])
    c = step_check(fine, coarse, 1e-6, 1e-4)
    assert c.outcome is Outcome.FAIL
    assert c.value == pytest.approx(1e-3)
    assert c.reason is Reason.STEP_CHECK_FAILED


def test_step_check_is_elementwise():
    # diff 1.5e-4 on a large element passes (allowance 1e-6 + 1e-4*10), but on a zero element it fails
    assert step_check([10.0, 0.0], [10.00015, 0.0], 1e-6, 1e-4).outcome is Outcome.PASS
    assert step_check([10.0, 0.0], [10.0, 1.5e-4], 1e-6, 1e-4).outcome is Outcome.FAIL


def test_step_check_value_and_threshold_describe_same_element():
    # passing input from review: diff 1.5e-4 on the large element, allowance 1e-6 + 1e-4*10
    c = step_check([10.0, 0.0], [10.00015, 0.0], 1e-6, 1e-4)
    assert c.outcome is Outcome.PASS
    assert c.value == pytest.approx(1.5e-4)
    assert c.threshold == pytest.approx(1e-6 + 1e-4*10.0)
    assert c.value <= c.threshold
    # failing input: the zero element is the offender
    c = step_check([10.0, 0.0], [10.0, 1.5e-4], 1e-6, 1e-4)
    assert c.outcome is Outcome.FAIL
    assert c.value == pytest.approx(1.5e-4)
    assert c.threshold == pytest.approx(1e-6)
    assert c.value > c.threshold


def test_step_check_non_finite_fails_without_nan_in_output():
    for fine, coarse in (([1.0, float("nan")], [1.0, 1.0]), ([1.0], [float("inf")])):
        c = step_check(fine, coarse, 1e-6, 1e-4)
        assert c.outcome is Outcome.FAIL and c.reason is Reason.NON_FINITE
        assert c.value is None and c.threshold is None
        assert c.message == "non-finite torque"
