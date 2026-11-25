"""Single-joint actuator force solver. Pure Python; no opensim.

Given the torque the actuator must add at one coordinate (`tau_assist`) and the actuator's
transmission `R` (m/rad) at that coordinate, find the axial force `f` with `R f = tau_assist`.
Positive force is push; `tau_act = R f`; `residual = tau_assist - tau_act`.

Nothing here is clamped (hard rule 3): a force in a direction the actuator cannot supply is
reported at its required value and marked infeasible.
"""

from __future__ import annotations

import math
import numbers
from dataclasses import dataclass

from griplab.core.case import Tolerances
from griplab.core.states import Feasibility, GripLabError, Reason

# The values the case parser accepts for a candidate's `allowed_direction`.
_DIRECTIONS = ("push", "pull", "both")


@dataclass(frozen=True)
class ForceSolution:
    coordinate: str
    required_assist_Nm: float | None
    transmission_m_per_rad: float
    force_N: float | None
    direction: str | None  # "push", "pull", "none" or None (unknown)
    produced_Nm: float | None
    residual_Nm: float | None
    feasibility: Feasibility
    reason: Reason | None
    support_assumption: str


def _f(x) -> float:
    """Plain float; adding 0.0 turns -0.0 into 0.0 so exact zeros print and compare as 0.0."""
    return float(x) + 0.0


def _number(value, name: str) -> float:
    """A finite plain float, or GripLabError. Strings, bools, None and other types are rejected."""
    if isinstance(value, bool) or not isinstance(value, numbers.Real):
        raise GripLabError(
            Reason.INVALID_INPUT, f"{name} must be a number, got {value!r}", name
        )
    x = _f(value)
    if not math.isfinite(x):
        raise GripLabError(Reason.NON_FINITE, f"{name} must be finite, got {value!r}", name)
    return x


def solve_single_joint(
    tau_assist: float | None,
    R: float,
    allowed_direction: str,
    tol: Tolerances,
    coordinate: str,
    support_assumption: str,
    *,
    unknown_reason: Reason = Reason.ASSISTANCE_UNRESOLVED,
) -> ForceSolution:
    """Solve `R f = tau_assist` for one coordinate.

    Rules, in order:

    1. `tau_assist is None`: nothing can be said. Force, produced torque and residual are None;
       the result is UNASSESSED with `unknown_reason` (default ASSISTANCE_UNRESOLVED; the
       caller passes the real upstream cause, e.g. LOAD_UNKNOWN).
    2. `|tau_assist| <= tol.residual_Nm`: no assistance is needed. Force 0, direction "none",
       produced 0, residual = `tau_assist`; FEASIBLE (whatever `R` is, and whichever
       direction is allowed).
    3. `|R| < tol.near_zero_R_m_per_rad`: the actuator has no leverage. Force is None,
       produced 0, residual = `tau_assist`; INFEASIBLE with ZERO_LEVERAGE.
    4. Otherwise `f = tau_assist / R`, produced `R f`, residual `tau_assist - R f`, and the
       direction comes from the sign of `f`. If `allowed_direction` does not include it the
       actuator cannot supply any of the torque: the result is INFEASIBLE with
       DIRECTION_NOT_ALLOWED, `force_N` is still the full required value (never clamped), the
       direction is as computed, but `produced_Nm` is 0 and `residual_Nm` is `tau_assist`.
       (A decision Michael can change: it makes the residual check fail for this case.)
       Otherwise `produced = R f` and FEASIBLE. FEASIBLE here covers direction only:
       force-magnitude limits are checked separately (Task 14), not by this solver.

    Raises GripLabError: INVALID_INPUT for an unknown `allowed_direction` or a `tau_assist`
    (other than None) or `R` that is not a real number (strings, bools, None for R);
    NON_FINITE for a NaN or infinite `tau_assist` or `R`, or when the force would overflow. NaN and infinity
    never reach a ForceSolution.
    """
    if allowed_direction not in _DIRECTIONS:
        raise GripLabError(
            Reason.INVALID_INPUT,
            f"allowed_direction must be one of {_DIRECTIONS}, got {allowed_direction!r}",
            "allowed_direction",
        )
    R = _number(R, "R")

    def solution(**kw) -> ForceSolution:
        return ForceSolution(
            coordinate=coordinate,
            transmission_m_per_rad=R,
            support_assumption=support_assumption,
            **kw,
        )

    if tau_assist is None:
        return solution(
            required_assist_Nm=None,
            force_N=None,
            direction=None,
            produced_Nm=None,
            residual_Nm=None,
            feasibility=Feasibility.UNASSESSED,
            reason=unknown_reason,
        )

    tau = _number(tau_assist, "tau_assist")

    if abs(tau) <= tol.residual_Nm:
        return solution(
            required_assist_Nm=tau,
            force_N=0.0,
            direction="none",
            produced_Nm=0.0,
            residual_Nm=tau,
            feasibility=Feasibility.FEASIBLE,
            reason=None,
        )

    if abs(R) < tol.near_zero_R_m_per_rad:
        return solution(
            required_assist_Nm=tau,
            force_N=None,
            direction=None,
            produced_Nm=0.0,
            residual_Nm=tau,
            feasibility=Feasibility.INFEASIBLE,
            reason=Reason.ZERO_LEVERAGE,
        )

    force = _f(tau / R)
    if not math.isfinite(force):
        raise GripLabError(
            Reason.NON_FINITE, "required force is not finite (overflow)", "force_N"
        )
    # force is never 0 here (rule 2 removed |tau| <= tol, rule 3 removed tiny R), so the
    # direction is push or pull only; "none" is produced only by rule 2.
    direction = "push" if force > 0 else "pull"
    allowed = allowed_direction == "both" or allowed_direction == direction
    if not allowed:
        # The actuator cannot push (or pull) at all, so none of the torque is supplied.
        return solution(
            required_assist_Nm=tau,
            force_N=force,
            direction=direction,
            produced_Nm=0.0,
            residual_Nm=tau,
            feasibility=Feasibility.INFEASIBLE,
            reason=Reason.DIRECTION_NOT_ALLOWED,
        )
    produced = _f(R * force)
    residual = _f(tau - produced)
    if not (math.isfinite(produced) and math.isfinite(residual)):
        raise GripLabError(
            Reason.NON_FINITE, "required force is not finite (overflow)", "force_N"
        )
    return solution(
        required_assist_Nm=tau,
        force_N=force,
        direction=direction,
        produced_Nm=produced,
        residual_Nm=residual,
        feasibility=Feasibility.FEASIBLE,
        reason=None,
    )
