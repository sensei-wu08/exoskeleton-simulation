"""Backend-independent kinematics helpers: finite-difference Jacobians, holding torque,
readback verification and the derivative-step check. Pure NumPy; no opensim."""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence

import numpy as np

from griplab.core.states import Check, GripLabError, Outcome, Reason


def verify_readback(
    requested: Mapping[str, float], actual: Mapping[str, float], tol: float = 1e-8
) -> None:
    """Raise ASSEMBLY_MISMATCH if the backend did not hold the requested coordinate values.

    Every mismatching coordinate is listed with its requested and actual value (rad).
    A requested coordinate missing from `actual` counts as a mismatch.
    """
    bad: list[str] = []
    for name, want in requested.items():
        if name not in actual:
            bad.append(f"{name}: requested {want!r} rad, not read back")
            continue
        got = actual[name]
        if not abs(got - want) <= tol:  # also catches NaN
            bad.append(f"{name}: requested {want!r} rad, actual {got!r} rad")
    if bad:
        raise GripLabError(
            Reason.ASSEMBLY_MISMATCH,
            "pose not held after assembly (tol "
            f"{tol:g} rad): " + "; ".join(bad),
        )


def jacobian_columns(
    point_fn: Callable[[Sequence[float]], Sequence[float]],
    q: Sequence[float],
    step: float,
) -> np.ndarray:
    """Central-difference Jacobian of a 3-vector point function.

    Returns shape (n, 3): row i is d(point)/d(q_i). `point_fn` receives the full vector q
    (a fresh list) with only coordinate i perturbed by +/- step.
    """
    if not step > 0:
        raise ValueError(f"step must be > 0, got {step!r}")
    base = [float(x) for x in q]
    J = np.zeros((len(base), 3), dtype=np.float64)
    for i in range(len(base)):
        plus = list(base)
        minus = list(base)
        plus[i] += step
        minus[i] -= step
        p_plus = np.asarray(point_fn(plus), dtype=np.float64)
        p_minus = np.asarray(point_fn(minus), dtype=np.float64)
        J[i] = (p_plus - p_minus) / (2.0 * step)
    return J


def holding_torques(J: np.ndarray, force: Sequence[float]) -> np.ndarray:
    """tau_hold = -J^T F; with J of shape (n_coords, 3) this is -J @ F."""
    J_arr = np.asarray(J, dtype=np.float64)
    F = np.asarray(force, dtype=np.float64)
    if J_arr.ndim != 2 or J_arr.shape[1] != 3:
        raise ValueError(f"J must have shape (n_coords, 3), got {J_arr.shape}")
    if F.shape != (3,):
        raise ValueError(f"force must have exactly 3 components, got shape {F.shape}")
    return -J_arr @ F


def step_check(
    tau_fine, tau_coarse, abs_tol: float, rel_tol: float, labels: Sequence[str] | None = None
) -> Check:
    """Compare torques from the fine and coarse derivative steps.

    Passes when every element satisfies |d_i| <= abs_tol + rel_tol * |tau_fine_i|.
    `value` and `threshold` describe the same element: the one using the largest share of
    its allowance (largest |d_i| / allowance_i). So `value` is that element's absolute
    difference (not necessarily the global maximum difference) and `threshold` is its
    allowance, and the check passes exactly when value <= threshold.
    With ``labels`` (one name per element, e.g. the coordinate order), the check's message names
    that worst element: ``"worst element: <label>"`` on a pass, appended in brackets on a fail
    (or says that no element differs when every difference is 0).
    Non-finite input fails with value=None, threshold=None and Reason.NON_FINITE.
    Raises ValueError if the arrays are not 1-D of equal length, labels do not match their length,
    or a tolerance is not a
    finite number >= 0 (bool and non-numeric values are rejected too).
    """
    fine = np.asarray(tau_fine, dtype=np.float64)
    coarse = np.asarray(tau_coarse, dtype=np.float64)
    if fine.ndim != 1 or coarse.ndim != 1 or fine.shape != coarse.shape:
        raise ValueError(
            "tau_fine and tau_coarse must be 1-D arrays of equal length, "
            f"got shapes {fine.shape} and {coarse.shape}"
        )
    if labels is not None and len(labels) != fine.shape[0]:
        raise ValueError(f"labels must have one name per element, got {len(labels)} for {fine.shape[0]}")
    for name, tol in (("abs_tol", abs_tol), ("rel_tol", rel_tol)):
        if isinstance(tol, bool) or not isinstance(tol, (int, float, np.integer, np.floating)):
            raise ValueError(f"{name} must be a number, got {type(tol).__name__}")
        if not (np.isfinite(tol) and tol >= 0):
            raise ValueError(f"{name} must be finite and >= 0, got {tol!r}")
    if not (np.all(np.isfinite(fine)) and np.all(np.isfinite(coarse))):
        return Check(
            "derivative_step", Outcome.FAIL, None, None, "N·m",
            Reason.NON_FINITE, "non-finite torque",
        )
    diff = np.abs(fine - coarse)
    allow = abs_tol + rel_tol * np.abs(fine)
    if diff.size == 0:
        return Check("derivative_step", Outcome.PASS, 0.0, float(abs_tol), "N·m")
    with np.errstate(divide="ignore", invalid="ignore"):
        ratio = np.where(allow > 0, diff / allow, np.where(diff == 0, 0.0, np.inf))
    worst = int(np.argmax(ratio))
    value = float(diff[worst])
    threshold = float(allow[worst])
    if labels is None:
        where = None
    elif value == 0.0:  # every difference is 0: argmax would name the first element arbitrarily
        where = "no element differs between the derivative steps"
    else:
        where = f"worst element: {labels[worst]}"
    if value <= threshold:
        return Check("derivative_step", Outcome.PASS, value, threshold, "N·m", message=where)
    message = f"torque changed by {value:g} N·m between derivative steps (allowed {threshold:g})"
    return Check(
        "derivative_step",
        Outcome.FAIL,
        value,
        threshold,
        "N·m",
        Reason.STEP_CHECK_FAILED,
        message if where is None else f"{message} ({where})",
    )
