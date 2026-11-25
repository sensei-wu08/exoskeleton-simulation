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
    return -np.asarray(J, dtype=np.float64) @ np.asarray(force, dtype=np.float64)


def step_check(tau_fine, tau_coarse, abs_tol: float, rel_tol: float) -> Check:
    """Compare torques from the fine and coarse derivative steps.

    Passes when every element satisfies |d_i| <= abs_tol + rel_tol * |tau_fine_i|.
    `value` is the largest absolute difference. `threshold` is the allowance at the
    element with the smallest margin, so value <= threshold holds exactly when it passes.
    """
    fine = np.asarray(tau_fine, dtype=np.float64)
    coarse = np.asarray(tau_coarse, dtype=np.float64)
    diff = np.abs(fine - coarse)
    allow = abs_tol + rel_tol * np.abs(fine)
    if diff.size == 0:
        return Check("derivative_step", Outcome.PASS, 0.0, float(abs_tol), "N·m")
    worst = int(np.argmin(allow - diff))
    value = float(diff.max())
    threshold = float(allow[worst])
    passed = bool(np.all(diff <= allow))
    if passed:
        return Check("derivative_step", Outcome.PASS, value, threshold, "N·m")
    return Check(
        "derivative_step",
        Outcome.FAIL,
        value,
        threshold,
        "N·m",
        Reason.STEP_CHECK_FAILED,
        f"torque changed by {diff[worst]:g} N·m between derivative steps (allowed {threshold:g})",
    )
