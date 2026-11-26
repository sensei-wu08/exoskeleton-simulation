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


# ---------------------------------------------------------------- input guards


@pytest.mark.parametrize(
    "J, force",
    [
        (np.zeros(3), (1.0, 2.0, 3.0)),            # 1-D J
        (np.zeros((2, 2)), (1.0, 2.0, 3.0)),       # wrong column count
        (np.zeros((3, 2, 3)), (1.0, 2.0, 3.0)),    # 3-D J
        (np.zeros((2, 3)), (1.0, 2.0)),            # force too short
        (np.zeros((2, 3)), (1.0, 2.0, 3.0, 4.0)),  # force too long
        (np.zeros((2, 3)), np.zeros((3, 1))),      # force not 1-D
    ],
)
def test_holding_torques_rejects_bad_shapes(J, force):
    with pytest.raises(ValueError, match=r"J|force"):
        holding_torques(J, force)


def test_holding_torques_zero_coordinates_is_empty():
    assert holding_torques(np.zeros((0, 3)), (1.0, 0.0, 0.0)).shape == (0,)


@pytest.mark.parametrize(
    "fine, coarse",
    [
        ([1.0, 2.0], [1.0]),                   # unequal length
        ([[1.0, 2.0]], [[1.0, 2.0]]),          # 2-D
        (1.0, 1.0),                            # 0-D
        ([1.0, 2.0], [[1.0], [2.0]]),          # mixed rank
    ],
)
def test_step_check_rejects_bad_shapes(fine, coarse):
    with pytest.raises(ValueError, match="tau"):
        step_check(fine, coarse, 1e-6, 1e-4)


@pytest.mark.parametrize(
    "abs_tol, rel_tol",
    [(-1e-6, 1e-4), (1e-6, -1e-4), (float("nan"), 1e-4), (1e-6, float("inf")), (float("inf"), 1e-4)],
)
def test_step_check_rejects_bad_tolerances(abs_tol, rel_tol):
    with pytest.raises(ValueError, match="tol"):
        step_check([1.0], [1.0], abs_tol, rel_tol)


def test_step_check_zero_tolerances_accepted():
    assert step_check([1.0], [1.0], 0.0, 0.0).outcome is Outcome.PASS
    assert step_check([1.0], [1.0 + 1e-9], 0.0, 0.0).outcome is Outcome.FAIL
    assert step_check([], [], 1e-6, 1e-4).outcome is Outcome.PASS


@pytest.mark.parametrize(
    "abs_tol, rel_tol",
    [(None, 1e-4), (1e-6, None), ("1e-6", 1e-4), (True, 1e-4), (1e-6, False), ([1e-6], 1e-4)],
)
def test_step_check_rejects_non_numeric_tolerances(abs_tol, rel_tol):
    with pytest.raises(ValueError, match="tol"):
        step_check([1.0], [1.0], abs_tol, rel_tol)


def test_step_check_names_the_worst_element_when_given_labels():
    # the second element uses the larger share of its allowance (1e-6 absolute only)
    c = step_check([10.0, 0.0], [10.00015, 5e-7], 1e-6, 1e-4, labels=("MCP2_flex", "PIP_flex"))
    assert c.outcome is Outcome.PASS
    assert c.value == pytest.approx(5e-7) and c.message == "worst element: PIP_flex"
    c = step_check([10.0, 0.0], [10.0, 1.5e-4], 1e-6, 1e-4, labels=("MCP2_flex", "PIP_flex"))
    assert c.outcome is Outcome.FAIL and c.message.endswith("(worst element: PIP_flex)")


def test_step_check_without_labels_is_unchanged():
    assert step_check([10.0, 0.0], [10.00015, 0.0], 1e-6, 1e-4).message is None


def test_step_check_labels_must_match_the_arrays():
    with pytest.raises(ValueError):
        step_check([1.0, 2.0], [1.0, 2.0], 1e-6, 1e-4, labels=("only_one",))


def test_step_check_names_no_worst_element_when_nothing_differs():
    c = step_check([1.0, 2.0], [1.0, 2.0], 1e-6, 1e-4, labels=("MCP2_flex", "PIP_flex"))
    assert c.outcome is Outcome.PASS and c.value == 0.0
    assert c.message == "no element differs between the derivative steps"
