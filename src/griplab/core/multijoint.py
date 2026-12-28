"""Coupled multi-joint, multi-actuator solver (G9.1-G9.6). Pure NumPy/SciPy; no opensim.

Several target joints and several actuators are solved at once: ``R f = tau`` with ``R`` the
(joints x actuators) transmission matrix, ``f`` the axial forces (positive is push) and ``tau``
the assistance torques. The residual is ``tau - R f``, as everywhere else in griplab.

A set is ``exact`` only when every row is met within ``residual_Nm`` on the true matrix with
every actuator inside its bounds, by the equality program, the banded program or fixed forces.
When every actuator is fixed (lower bound equal to upper) nothing is solved: the objective is
``fixed_actuators`` and the set is ``exact`` if those forces meet every row, else ``approximate``.
Otherwise the solver tries, in order:

* Equality program: minimise the total force ``sum |f|`` (an L1 linear program, HiGHS) subject
  to ``R f = tau`` and each actuator's force bounds. Accepted as ``exact``
  (``min_total_force_L1``).
* Banded program: the same objective with each row only required to lie within a band just
  inside ``residual_Nm`` of its demand. Accepted as ``exact`` with its own objective
  (``min_total_force_L1_within_tolerance``), because it may leave each joint short by up to the
  band: the forces are slightly lower than the equality would give.
* Fallback: bounded least squares (BVLS). The status is ``approximate``, the result is always
  ``INFEASIBLE``, and every joint's residual is reported (hard rule 3). Nothing is clamped and
  then called a success.
* A demand that is unknown (``None``) is not solved: ``unassessed``, forces ``None``.

The L1 minimum is a vertex of the feasible set, and when the solution is not unique (more
actuators than joints, or rank deficiency) the particular split of force between actuators is
the solver's choice: only the residual and the total force are guaranteed, and the diagnostics
(``OVER_ACTUATED``, ``NON_UNIQUE`` ...) say so.

``solve_coupled`` is the core solve and has no limits to check, so even an exact result is only
``UNASSESSED`` there. ``evaluate_coupled`` adds the per-actuator and per-joint checks; only then
can a result be ``FEASIBLE``.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, replace

import numpy as np

from griplab.core.actuator import ActuatorGeometry
from griplab.core.case import Candidate, Hardware, Scope, Tolerances
from griplab.core.demand import Demand
from griplab.core.feasibility import (
    rating,
    check_force_limit,
    check_length_range,
    check_residual,
    cross_check_for_feasibility,
    overall_feasibility,
    unmodelled_checks,
    without_hardware,
)
from griplab.core.parsing import as_float
from griplab.core.sweep import SAMPLING_NOTE
from griplab.core.states import (
    Check,
    Feasibility,
    GripLabError,
    Outcome,
    Reason,
    Source,
    STATUS_APPROXIMATE,
    STATUS_EXACT,
    STATUS_UNASSESSED,
)


OBJECTIVE_L1 = "min_total_force_L1"
OBJECTIVE_L1_BAND = "min_total_force_L1_within_tolerance"
OBJECTIVE_LSQ = "bounded_least_squares"
OBJECTIVE_FIXED = "fixed_actuators"
OBJECTIVE_NONE = "not_solved"

# A solver result may sit this far outside a bound through round-off (N). It is snapped to the
# bound so that a force exactly at a rating is not read as over it; anything further out is not
# trusted and is not snapped.
_SNAP_N = 1e-7
# The banded program's band, as a fraction of residual_Nm. The 0.1 % margin keeps the banded answer
# strictly inside the tolerance, so the true-matrix gate is not decided by solver round-off.
_BAND_FRACTION = 0.999
_LP_TOLERANCE = 1e-10  # HiGHS primal/dual feasibility tolerance (its smallest allowed value)


@dataclass(frozen=True)
class CoupledSolution:
    pose_id: str
    coordinate_order: tuple[str, ...]
    actuator_ids: tuple[str, ...]
    # R in m/rad, rows are coordinates and columns are actuators. () when it is not known
    # (a candidate's geometry failed, so there is no matrix).
    matrix_m_per_rad: tuple[tuple[float, ...], ...]
    rank: int | None
    status: str  # "exact", "approximate" or "unassessed"
    forces_N: tuple[float | None, ...]
    produced_Nm: tuple[float | None, ...]
    residual_Nm: tuple[float | None, ...]
    # Torque the actuators put on every non-target independent coordinate (R_nontarget . f).
    # The ideal supports absorb it (G9.5); it is reported, not judged.
    support_torque_Nm: dict[str, float | None]
    # (1 - assist_fraction) * (hold - human) per target row: the demand left to the human.
    unassigned_demand_Nm: dict[str, float | None]
    objective: str
    diagnostics: tuple[Reason, ...]
    checks: tuple[Check, ...]
    feasibility: Feasibility
    # The weakest source of every candidate's geometry and the hardware (set by the pipeline).
    source: Source | None = None
    # Why a result is unassessed, in words (names the actuator when one failed).
    message: str | None = None


# ------------------------------------------------------------------ inputs


def transmission_matrix(
    geometries: Sequence[ActuatorGeometry], coordinates: Sequence[str]
) -> np.ndarray:
    """R with shape ``(len(coordinates), len(geometries))``: rows are coordinates, columns are
    actuators, in the order given. Entries are looked up by coordinate *name* in each
    geometry's own ``coordinate_order``, so differing orders are never mixed up."""
    out = np.zeros((len(coordinates), len(geometries)), dtype=np.float64)
    for j, g in enumerate(geometries):
        index = {name: k for k, name in enumerate(g.coordinate_order)}
        for i, name in enumerate(coordinates):
            if name not in index:
                raise GripLabError(
                    Reason.COORDINATE_NOT_FOUND,
                    f"actuator {g.candidate_id!r} has no transmission for coordinate {name!r}",
                )
            out[i, j] = g.transmission_m_per_rad[index[name]]
    return out


def force_bounds(candidate: Candidate, hw: Hardware | None) -> tuple[float, float]:
    """``(lower, upper)`` axial force in N for one actuator (positive is push).

    push gives ``(0, max_push)``, pull ``(-max_pull, 0)`` and both ``(-max_pull, max_push)``.
    An unknown rating (no hardware, or ``None``) is unbounded, ``inf``; a real 0 N rating is a
    limit and stays 0 (``inf if rating is None else rating``, never ``rating or inf``).
    """
    push = rating(hw, "max_push_N")
    pull = rating(hw, "max_pull_N")
    push = math.inf if push is None else push
    pull = math.inf if pull is None else pull
    direction = candidate.allowed_direction
    if direction == "push":
        return (0.0, push)
    if direction == "pull":
        return (as_float(-pull), 0.0)
    if direction == "both":
        return (as_float(-pull), push)
    raise GripLabError(
        Reason.INVALID_INPUT,
        f"candidate {candidate.id!r}: allowed_direction must be push, pull or both, "
        f"got {direction!r}",
    )


# ------------------------------------------------------------------ solve


def _shape_diagnostics(R: np.ndarray, rank: int, near_zero: float) -> tuple[Reason, ...]:
    n_rows, n_act = R.shape
    found: list[Reason] = []
    if n_act < n_rows:
        found.append(Reason.UNDER_ACTUATED)
    if n_act > n_rows:
        found.append(Reason.OVER_ACTUATED)
    no_leverage_row = bool(np.any(np.all(np.abs(R) < near_zero, axis=1)))
    if rank < min(n_rows, n_act) or no_leverage_row:
        found.append(Reason.RANK_DEFICIENT)
    if rank < n_act:
        found.append(Reason.NON_UNIQUE)
    if no_leverage_row:
        found.append(Reason.ZERO_LEVERAGE)
    return tuple(found)


def _validate(R, tau, bounds, coordinate_order, actuator_ids) -> np.ndarray:
    """Shape and bounds problems are a malformed call and raise GripLabError. A non-finite R or
    tau is data, not a malformed call: ``solve_coupled`` turns that into an unassessed result."""
    R = np.array(R, dtype=np.float64)
    if R.ndim != 2 or R.shape[0] == 0 or R.shape[1] == 0:
        raise GripLabError(
            Reason.INVALID_INPUT, f"R must be a non-empty 2-D matrix, got shape {R.shape}"
        )
    m, n = R.shape
    for name, got, want in (
        ("tau_assist", len(tau), m),
        ("coordinate_order", len(coordinate_order), m),
        ("bounds", len(bounds), n),
        ("actuator_ids", len(actuator_ids), n),
    ):
        if got != want:
            raise GripLabError(
                Reason.INVALID_INPUT, f"{name} has {got} entries; R has shape {m} x {n}", name
            )
    for lo, hi in bounds:
        if math.isnan(lo) or math.isnan(hi) or lo > hi:
            raise GripLabError(Reason.INVALID_INPUT, f"invalid force bounds ({lo!r}, {hi!r})")
    return R


def _snap(f: np.ndarray, lo: np.ndarray, hi: np.ndarray) -> np.ndarray | None:
    """f with round-off past a bound snapped onto it; None if any value is further out than that."""
    if np.any(f < lo - _SNAP_N) or np.any(f > hi + _SNAP_N):
        return None
    return np.minimum(np.maximum(f, lo), hi)


class _SolverFailure(Exception):
    """The numerical solver failed in a way that is neither 'solved' nor 'infeasible'."""


def _l1_exact(
    R: np.ndarray, tau: np.ndarray, lo: np.ndarray, hi: np.ndarray, near_zero: float,
    band: float = 0.0,
):
    """Min sum|f| subject to lo <= f <= hi and, with ``band == 0``, R f = tau; with ``band > 0``,
    |R f - tau| <= band on every row instead. ``band`` is in N·m and must be >= 0 (ValueError
    otherwise). The force vector, or None when the program is infeasible. The rows are scaled to
    unit largest entry so the solver's absolute tolerance is in newtons, not in N·m (R is about
    1e-3 m/rad, so N·m would be 1000x looser); the band is scaled with its row. Exactness itself
    is decided later from the unscaled residual."""
    if not band >= 0.0:  # also refuses NaN
        raise ValueError(f"band must be >= 0 N·m, got {band!r}")
    m, k = R.shape
    scale = np.max(np.abs(R), axis=1)
    scale = np.where(scale >= near_zero, scale, 1.0)
    Rs, ts = R / scale[:, None], tau / scale
    c = np.concatenate([np.zeros(k), np.ones(k)])
    rows = np.hstack([Rs, np.zeros((m, k))])
    eye = np.eye(k)
    A_ub = np.vstack([np.hstack([eye, -eye]), np.hstack([-eye, -eye])])
    b_ub = np.zeros(2 * k)
    if band > 0.0:
        # ts - band/scale <= Rs f <= ts + band/scale, written as two upper-bound rows per joint
        A_ub = np.vstack([A_ub, rows, -rows])
        b_ub = np.concatenate([b_ub, ts + band / scale, -(ts - band / scale)])
        A_eq = b_eq = None
    else:
        A_eq, b_eq = rows, ts
    var_bounds = [
        (None if math.isinf(a) else a, None if math.isinf(b) else b) for a, b in zip(lo, hi)
    ] + [(0.0, None)] * k
    res = linprog(
        c, A_ub=A_ub, b_ub=b_ub, A_eq=A_eq, b_eq=b_eq, bounds=var_bounds, method="highs",
        options={
            "primal_feasibility_tolerance": _LP_TOLERANCE,
            "dual_feasibility_tolerance": _LP_TOLERANCE,
        },
    )
    if res.status == 0:
        return np.asarray(res.x[:k], dtype=np.float64)
    if res.status == 2:  # infeasible: the bounds (or the rows) make an exact solution impossible
        return None
    raise _SolverFailure(f"linear program did not finish (status {res.status}: {res.message})")


def _scipy_solvers():
    """SciPy's two solvers, imported on first use: only a coupled solve needs them."""
    from scipy.optimize import linprog, lsq_linear

    return linprog, lsq_linear


def linprog(*args, **kwargs):
    return _scipy_solvers()[0](*args, **kwargs)


def lsq_linear(*args, **kwargs):
    return _scipy_solvers()[1](*args, **kwargs)


def _bounded_least_squares(R: np.ndarray, tau: np.ndarray, lo: np.ndarray, hi: np.ndarray):
    res = lsq_linear(R, tau, bounds=(lo, hi), method="bvls", tol=1e-12)
    if res.status < 0 or not np.all(np.isfinite(res.x)):
        raise _SolverFailure(f"bounded least squares failed (status {res.status}: {res.message})")
    return np.asarray(res.x, dtype=np.float64)


def _solve_forces(
    R: np.ndarray, tau: np.ndarray, bounds: Sequence[tuple[float, float]], tol: Tolerances
) -> tuple[np.ndarray, str, str]:
    """``(forces, status, objective)``. Fixed actuators (lower == upper) are held at that value
    and removed from the unknowns; they are put back in the returned vector."""
    near_zero = tol.near_zero_R_m_per_rad
    lo = np.array([b[0] for b in bounds], dtype=np.float64)
    hi = np.array([b[1] for b in bounds], dtype=np.float64)
    fixed = lo == hi
    f = np.where(fixed, lo, 0.0)
    free = ~fixed

    def exact(vec: np.ndarray) -> bool:  # always judged with the true matrix
        return bool(np.max(np.abs(tau - R @ vec)) <= tol.residual_Nm)

    # A row whose every |entry| is below near_zero_R has no leverage, here as everywhere else.
    # The solvers must not use it, or unbounded forces could "meet" it with absurdly large
    # forces through a sub-threshold entry. They see it as a zero row (met only if its tau is
    # 0); the residual and the produced torque still come from the true matrix.
    dead = np.all(np.abs(R) < near_zero, axis=1)
    R_used = np.where(dead[:, None], 0.0, R)
    tau_eff = tau - R_used[:, fixed] @ f[fixed]

    if not free.any():  # nothing to solve: the forces are given, the residual is what it is
        return f, STATUS_EXACT if exact(f) else STATUS_APPROXIMATE, OBJECTIVE_FIXED

    Rf, lof, hif = R_used[:, free], lo[free], hi[free]

    def accepted(band: float) -> np.ndarray | None:
        attempt = _l1_exact(Rf, tau_eff, lof, hif, near_zero, band)
        if attempt is None:
            return None
        snapped = _snap(attempt, lof, hif)
        if snapped is None:
            return None
        candidate = f.copy()
        candidate[free] = snapped
        return candidate if exact(candidate) else None

    # The equality program first, so a set it solves always gets the same forces; the banded
    # program only for what the equality cannot meet. Either is accepted only through the
    # true-matrix check.
    candidate = accepted(0.0)
    if candidate is not None:
        return candidate, STATUS_EXACT, OBJECTIVE_L1
    candidate = accepted(_BAND_FRACTION * tol.residual_Nm)
    if candidate is not None:
        return candidate, STATUS_EXACT, OBJECTIVE_L1_BAND
    f[free] = _bounded_least_squares(Rf, tau_eff, lof, hif)
    snapped = _snap(f[free], lof, hif)
    if snapped is None:
        raise _SolverFailure("bounded least squares returned a force outside its bounds")
    f[free] = snapped
    # Neither linear program met every row within residual_Nm inside the bounds, so this stays
    # approximate even if the least-squares residual happens to be small: only an accepted
    # linear-program solution (or fixed forces that meet the rows) is 'exact'.
    return f, STATUS_APPROXIMATE, OBJECTIVE_LSQ


def unassessed_solution(
    pose_id: str,
    coordinate_order: Sequence[str],
    actuator_ids: Sequence[str],
    diagnostics: Sequence[Reason],
    message: str | None = None,
    *,
    matrix: np.ndarray | None = None,
    rank: int | None = None,
) -> CoupledSolution:
    """A result that could not be solved: forces, produced torque and residuals are ``None``
    (unknown, never 0) and the diagnostics say why. ``matrix`` and ``rank`` are given when they
    are known."""
    rows, cols = len(coordinate_order), len(actuator_ids)
    return CoupledSolution(
        pose_id=pose_id,
        coordinate_order=tuple(coordinate_order),
        actuator_ids=tuple(actuator_ids),
        matrix_m_per_rad=() if matrix is None else tuple(tuple(as_float(x) for x in r) for r in matrix),
        rank=rank,
        status=STATUS_UNASSESSED,
        forces_N=(None,) * cols,
        produced_Nm=(None,) * rows,
        residual_Nm=(None,) * rows,
        support_torque_Nm={},
        unassigned_demand_Nm={},
        objective=OBJECTIVE_NONE,
        diagnostics=tuple(diagnostics),
        checks=(),
        feasibility=Feasibility.UNASSESSED,
        message=message,
    )


def solve_coupled(
    pose_id: str,
    R: np.ndarray,
    tau_assist: Sequence[float | None],
    bounds: Sequence[tuple[float, float]],
    coordinate_order: Sequence[str],
    actuator_ids: Sequence[str],
    tol: Tolerances,
) -> CoupledSolution:
    """Solve ``R f = tau_assist`` within ``bounds`` (see the module docstring).

    ``R`` is (joints x actuators); ``bounds`` is one ``(lower, upper)`` per actuator. ``checks``
    is empty here and ``feasibility`` follows the status only: ``approximate`` is INFEASIBLE,
    anything else UNASSESSED, because no limit has been checked yet. Never raises for a solver
    failure (that is ``unassessed`` with SOLVER_FAILED and a message), nor for a non-finite R or
    tau (``unassessed`` with NON_FINITE, carrying no matrix); a malformed shape raises GripLabError.
    A missing or damaged SciPy raises: a broken installation is not an unsolved pose.
    """
    _scipy_solvers()
    R = _validate(R, tau_assist, bounds, coordinate_order, actuator_ids)
    near_zero = tol.near_zero_R_m_per_rad
    if not np.all(np.isfinite(R)) or any(t is not None and not math.isfinite(t) for t in tau_assist):
        what = "the transmission matrix" if not np.all(np.isfinite(R)) else "an assistance target"
        return unassessed_solution(
            pose_id, coordinate_order, actuator_ids, (Reason.NON_FINITE,),
            f"{what} is not finite, so nothing is solved",
        )
    diagnostics: tuple[Reason, ...] = ()
    rank: int | None = None
    try:
        # matrix_rank counts singular values > tol; "no leverage" is < near_zero, so a value of
        # exactly near_zero counts: the tolerance is the float just below it.
        rank = int(np.linalg.matrix_rank(R, tol=float(np.nextafter(near_zero, 0.0))))
        diagnostics = _shape_diagnostics(R, rank, near_zero)
        if any(t is None for t in tau_assist):
            return unassessed_solution(
                pose_id, coordinate_order, actuator_ids, (Reason.ASSISTANCE_UNRESOLVED,),
                "an assistance target is unknown, so nothing is solved",
                matrix=R, rank=rank,
            )
        tau = np.array([float(t) for t in tau_assist], dtype=np.float64)
        forces, status, objective = _solve_forces(R, tau, bounds, tol)
    except Exception as exc:  # a solver failure becomes an unassessed result with reason solver_failed
        return unassessed_solution(
            pose_id, coordinate_order, actuator_ids, (Reason.SOLVER_FAILED, *diagnostics),
            f"the solver failed: {type(exc).__name__}: {exc}", matrix=R, rank=rank,
        )
    produced = R @ forces
    residual = tau - produced
    if status == STATUS_APPROXIMATE:
        diagnostics = (*diagnostics, Reason.APPROXIMATE_ONLY)
    return CoupledSolution(
        pose_id=pose_id,
        coordinate_order=tuple(coordinate_order),
        actuator_ids=tuple(actuator_ids),
        matrix_m_per_rad=tuple(tuple(as_float(x) for x in row) for row in R),
        rank=rank,
        status=status,
        forces_N=tuple(as_float(x) for x in forces),
        produced_Nm=tuple(as_float(x) for x in produced),
        residual_Nm=tuple(as_float(x) for x in residual),
        support_torque_Nm={},
        unassigned_demand_Nm={},
        objective=objective,
        diagnostics=diagnostics,
        checks=(),
        feasibility=_status_feasibility(status),
    )


def _status_feasibility(status: str) -> Feasibility:
    return Feasibility.INFEASIBLE if status == STATUS_APPROXIMATE else Feasibility.UNASSESSED


# ------------------------------------------------------------------ evaluation


def _direction_check(cand: Candidate, force: float | None, unknown_reason: Reason) -> Check:
    """PASS when the force sign is allowed (a zero force always passes), FAIL
    DIRECTION_NOT_ALLOWED otherwise; an unknown force is UNASSESSED."""
    name, unit = f"direction:{cand.id}", "N"
    if force is None:
        return Check(name, Outcome.UNASSESSED, None, None, unit, unknown_reason,
                     "force direction unknown")
    if force == 0.0:
        return Check(name, Outcome.PASS, 0.0, None, unit, None, "no force required")
    kind = "push" if force > 0 else "pull"
    if cand.allowed_direction in ("both", kind):
        return Check(name, Outcome.PASS, force, None, unit, None, f"required {kind} is allowed")
    return Check(name, Outcome.FAIL, force, None, unit, Reason.DIRECTION_NOT_ALLOWED,
                 f"required {kind} not allowed for actuator {cand.id!r}")


_AT_BOUND_N = 1e-9  # an actuator this close to a force bound is "held" there by the bounded fit
HELD_AT_BOUND = "held at its bound by the bounded fit; the required force is not known"


def _held_checks(cand: Candidate, force: float, bounds: tuple[float, float]) -> list[Check] | None:
    """Direction and force-limit checks for an actuator of an *approximate* result that sits on a
    bound: the fit stopped there, so the force the joints actually need is not known.
    Both are UNASSESSED / APPROXIMATE_ONLY: a pass would be false and a fail a guess. None when
    the actuator is not on a bound (its fitted force is then an interior value)."""
    if not any(math.isfinite(b) and abs(force - b) <= _AT_BOUND_N for b in bounds):
        return None
    return [
        Check(f"{name}:{cand.id}", Outcome.UNASSESSED, force, None, "N", Reason.APPROXIMATE_ONLY,
              HELD_AT_BOUND)
        for name in ("direction", "force_limit")
    ]


def _fitted_direction_check(cand: Candidate, force: float) -> Check:
    """Direction check of an interior actuator in an approximate result: the bounds keep its sign
    in the allowed direction, but the force is a fit, never a requirement."""
    name, unit = f"direction:{cand.id}", "N"
    kind = "zero" if force == 0.0 else ("push" if force > 0 else "pull")
    return Check(name, Outcome.PASS, force, None, unit, None,
                 f"fitted force is {kind} within its bounds (bounded fit, not the required force)")


def _combine(status: str, checks: Sequence[Check]) -> Feasibility:
    """The checks' feasibility, except that an approximate result is always INFEASIBLE."""
    if status == STATUS_APPROXIMATE:
        return Feasibility.INFEASIBLE
    return overall_feasibility(checks)[0]


def evaluate_coupled(
    sol: CoupledSolution,
    geometries: Sequence[ActuatorGeometry],
    candidates: Sequence[Candidate],
    hw: Hardware | None,
    tol: Tolerances,
    R_nontarget: np.ndarray,
    nontarget_coords: Sequence[str],
    unassigned: Mapping[str, float | None],
) -> CoupledSolution:
    """Fill the checks, the support torques and the unassigned demand of a solution.

    For every actuator: direction, force limit, length range and the transmission cross-check
    (named ``<check>:<actuator id>``); for every row: the residual (``residual:<coordinate>``);
    then the physical-review items, which decide nothing. ``feasibility`` is
    ``overall_feasibility`` of the modelled checks, except that ``approximate`` is always
    INFEASIBLE (the same anti-goal as the single-joint path).

    ``support_torque_Nm`` is ``R_nontarget . f`` for every non-target coordinate given (all of
    the backend's, including ones outside the demand), or ``None`` for each when the forces are
    unknown. ``unassigned`` is stored as given.
    """
    ids = sol.actuator_ids
    if (
        tuple(g.candidate_id for g in geometries) != ids
        or tuple(c.id for c in candidates) != ids
    ):
        raise GripLabError(
            Reason.INVALID_INPUT,
            "geometries and candidates must be the solution's actuators, in the same order",
        )
    Rn = np.asarray(R_nontarget, dtype=np.float64).reshape(len(nontarget_coords), len(ids))
    unknown_reason = sol.diagnostics[0] if sol.diagnostics else Reason.NOT_MODELLED
    checks: list[Check] = []
    approximate = sol.status == STATUS_APPROXIMATE
    for cand, geometry, force in zip(candidates, geometries, sol.forces_N, strict=True):
        held = (
            _held_checks(cand, force, force_bounds(cand, hw))
            if approximate and force is not None else None
        )
        force_check = replace(
            check_force_limit(force, hw, unknown_reason=unknown_reason),
            name=f"force_limit:{cand.id}",
        )
        if approximate and held is None and force is not None and force_check.outcome is Outcome.PASS:
            # an interior actuator of a bounded fit: its force is a fit, never a requirement, and
            # a zero fit must not read "no force required"
            force_check = replace(
                force_check,
                message=f"fitted force {force:g} N is within its rating "
                "(bounded fit, not the required force)",
            )
        length_check = replace(
            check_length_range(geometry.length_m, hw, unknown_reason=unknown_reason),
            name=f"length_range:{cand.id}",
        )
        force_check, length_check = without_hardware(force_check, hw), without_hardware(length_check, hw)
        if held is not None:
            direction_check, force_check = held
        elif approximate and force is not None:
            direction_check = _fitted_direction_check(cand, force)
        else:
            direction_check = _direction_check(cand, force, unknown_reason)
        checks += [
            direction_check,
            force_check,
            length_check,
            replace(
                cross_check_for_feasibility(geometry.cross_check),
                name=f"{geometry.cross_check.name}:{cand.id}",
            ),
        ]
    for coord, residual in zip(sol.coordinate_order, sol.residual_Nm, strict=True):
        checks.append(
            check_residual(coord, residual, tol.residual_Nm, unknown_reason=unknown_reason)
        )
    checks += unmodelled_checks()

    if any(f is None for f in sol.forces_N):
        support = {c: None for c in nontarget_coords}
    else:
        torque = Rn @ np.array(sol.forces_N, dtype=np.float64)
        support = {c: as_float(t) for c, t in zip(nontarget_coords, torque, strict=True)}
    return replace(
        sol,
        checks=tuple(checks),
        support_torque_Nm=support,
        unassigned_demand_Nm=dict(unassigned),
        feasibility=_combine(sol.status, checks),
    )


def with_checks(sol: CoupledSolution, extra: Sequence[Check]) -> CoupledSolution:
    """The solution with more checks (for example a sweep's stroke and speed) and its feasibility
    recomputed by the same rule as ``evaluate_coupled``."""
    checks = (*sol.checks, *extra)
    return replace(sol, checks=checks, feasibility=_combine(sol.status, checks))


def unassigned_demand(demand: Demand, scope: Scope) -> dict[str, float | None]:
    """``(1 - assist_fraction) * (hold - human)`` for each target row; ``None`` when the holding
    torque or the human contribution is unknown (never 0)."""
    holding = (
        None if demand.holding_Nm is None
        else dict(zip(demand.coordinate_order, demand.holding_Nm, strict=True))
    )
    out: dict[str, float | None] = {}
    for coord in demand.target_coordinates:
        human = scope.human_contribution_Nm.get(coord)
        if holding is None or human is None:
            out[coord] = None
        else:
            out[coord] = as_float((1.0 - scope.assist_fraction) * (holding[coord] - human))
    return out


def coupled_geometry(
    geometry: ActuatorGeometry, targets: Sequence[str], tol: Tolerances
) -> ActuatorGeometry:
    """The geometry with its per-actuator zero-leverage warnings made fit for a coupled run.

    ``actuator_geometry`` warns ZERO_LEVERAGE for every target an actuator has no leverage on.
    In a coupled run each actuator is expected to act on only some of the targets, so those are
    false alarms. They are dropped unless the actuator has no leverage on *any* target (it can
    then help none of them, a real alarm, kept as it was). A target that *no* actuator reaches
    is judged per row of the matrix instead (ZERO_LEVERAGE and RANK_DEFICIENT in the solution's
    diagnostics). Every other warning is kept.
    """
    index = {name: k for k, name in enumerate(geometry.coordinate_order)}
    leverage = [abs(geometry.transmission_m_per_rad[index[t]]) for t in targets if t in index]
    if not leverage or all(r < tol.near_zero_R_m_per_rad for r in leverage):
        return geometry
    kept = tuple(w for w in geometry.warnings if w[0] is not Reason.ZERO_LEVERAGE)
    return replace(geometry, warnings=kept)


# ------------------------------------------------------------------ direction changes (sweeps)

_ZERO_FORCE_N = 1e-9  # below this a force is "no force", not a direction


@dataclass(frozen=True)
class CoupledDirectionChange:
    """An actuator whose force changes sign between two exactly solved poses of a coupled sweep."""

    actuator_id: str
    pose_id: str  # the pose where the new direction is seen
    previous_pose_id: str  # the previous exactly solved pose with a non-zero force
    previous_direction: str  # "push" or "pull"
    direction: str
    reason: Reason
    message: str


def coupled_direction_changes(
    solutions: Sequence[CoupledSolution | None],
) -> tuple[CoupledDirectionChange, ...]:
    """Sign changes of each actuator's force along a coupled sweep, in pose order.

    Only poses whose status is ``exact`` count: an approximate force is a fit, not a requirement,
    and an unassessed one is unknown. A zero force (within 1 nN) is no direction and neither
    starts nor ends a change, as in the single-joint summary. A change is reported against the
    previous exactly solved pose in which that actuator had a non-zero force. The reason is
    FORCE_DIRECTION_CHANGE and the message carries the sampling note: nothing between two poses
    is known (G8). A warning, never a failure.
    """
    changes: list[CoupledDirectionChange] = []
    last: dict[str, tuple[str, str]] = {}  # actuator -> (pose id, direction)
    for sol in solutions:
        if sol is None or sol.status != STATUS_EXACT:
            continue
        for aid, force in zip(sol.actuator_ids, sol.forces_N, strict=True):
            if force is None or abs(force) <= _ZERO_FORCE_N:
                continue
            direction = "push" if force > 0 else "pull"
            if aid in last and last[aid][1] != direction:
                prev_pose, prev_direction = last[aid]
                changes.append(CoupledDirectionChange(
                    actuator_id=aid, pose_id=sol.pose_id, previous_pose_id=prev_pose,
                    previous_direction=prev_direction, direction=direction,
                    reason=Reason.FORCE_DIRECTION_CHANGE,
                    message=(
                        f"force direction of actuator {aid!r} changes from {prev_direction} at "
                        f"{prev_pose} to {direction} at {sol.pose_id} (exactly solved poses); "
                        f"{SAMPLING_NOTE}"
                    ),
                ))
            last[aid] = (sol.pose_id, direction)
    return tuple(changes)
