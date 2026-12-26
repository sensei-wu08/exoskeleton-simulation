"""Per-criterion hardware, residual and physical-review checks. Pure Python; no opensim.

Each check returns a fully populated `Check`: the compared quantity (`value`), the limit it was
compared with (`threshold`, None when the limit is unknown), the `unit`, a `reason` and a short
`message`. Limits are inclusive: a value exactly equal to a limit passes.

Hard rule 4: a limit that is unknown makes the check UNASSESSED, never PASS, and an unknown
value is never read as 0. The reason says why the limit is unknown: a case with no `hardware`
key at all is MISSING_FIELD (callers apply `without_hardware`); a hardware profile whose rating
is null is LIMIT_UNKNOWN (what the check functions here return, as they cannot tell the two
apart from the rating alone).
Hard rule 3: nothing is clamped; a value over a limit is reported as measured and fails.
"""

from __future__ import annotations

import dataclasses
import math
from collections.abc import Sequence

from griplab.core.case import Hardware
from griplab.core.parsing import as_float
from griplab.core.solver1d import ForceSolution
from griplab.core.states import Check, Feasibility, GripLabError, Outcome, Reason

# Modelled-or-not review items. They are always listed, always UNASSESSED, and never decide
# the modelled feasibility.
UNMODELLED = (
    "collision",
    "clearance",
    "buckling",
    "bracket_strap_loads",
    "skin_pressure",
    "comfort",
)

# `max - min` of lengths is a computed difference, so a stroke that equals the rating on paper
# can overshoot it by floating-point noise (0.07 - 0.01 > 0.06). One picometre of slack keeps
# such a stroke a PASS. It is far below any physical meaning.
_STROKE_SLACK_M = 1e-12
# The same floating-point argument for a rate (|dL| / dt is a computed quotient): a picometre
# per second of slack, far below any physical meaning.
_SPEED_SLACK_M_PER_S = 1e-12
# A stroke is a difference between poses.
_MIN_STROKE_POSES = 2


def _finite(x: float, name: str) -> float:
    x = float(x)
    if not math.isfinite(x):
        raise GripLabError(Reason.NON_FINITE, f"{name} must be finite, got {x!r}", name)
    return as_float(x)  # -0.0 becomes 0.0


def rating(hw: Hardware | None, attr: str) -> float | None:
    """A hardware limit as a finite non-negative float, or None when unknown.

    A negative or non-finite limit can only come from a Hardware built without the parser
    (which rejects them), so it is an input error, not an unknown.
    """
    value = None if hw is None else getattr(hw, attr)
    if value is None:
        return None
    value = _finite(value, attr)
    if value < 0:
        raise GripLabError(Reason.INVALID_INPUT, f"{attr} must be >= 0, got {value!r}", attr)
    return value


_UNTRUSTED_TRANSMISSION = "the transmission is not trusted, so the candidate is not judged on it"


def cross_check_for_feasibility(check: Check) -> Check:
    """The R-versus-dL/dq cross-check as it enters a candidate's verdict.

    A FAIL means griplab does not trust its own transmission R, not that the mount cannot work,
    so it becomes UNASSESSED: the verdict can then move only from infeasible to unassessed, never
    to feasible. The name, value, threshold, unit and reason are kept, and the message says why.
    Any other outcome is returned unchanged. The measured check (``geometry.cross_check``) is
    left as it is, so the geometry record still shows the raw FAIL.
    """
    if check.outcome is not Outcome.FAIL:
        return check
    message = (
        _UNTRUSTED_TRANSMISSION if check.message is None
        else f"{check.message}; {_UNTRUSTED_TRANSMISSION}"
    )
    return dataclasses.replace(check, outcome=Outcome.UNASSESSED, message=message)


def without_hardware(check: Check, hw: Hardware | None) -> Check:
    """Name the real cause when the case has no hardware profile at all.

    A check the functions above left UNASSESSED with LIMIT_UNKNOWN is, when ``hw`` is None, an
    unknown limit because the case has no ``hardware`` key: MISSING_FIELD. With a profile (whose
    rating is null) the check is returned unchanged, as is every other result (a pass, a fail,
    a not-applicable, or an unassessed check whose reason is its own, such as an unknown force).
    """
    if hw is None and check.outcome is Outcome.UNASSESSED and check.reason is Reason.LIMIT_UNKNOWN:
        return dataclasses.replace(
            check, reason=Reason.MISSING_FIELD, message="the case has no hardware profile"
        )
    return check


def check_force_limit(
    force_N: float | None,
    hw: Hardware | None,
    *,
    unknown_reason: Reason,
) -> Check:
    """Compare the required axial force with the push or pull rating (positive = push).

    Push compares `f` with `max_push_N`; pull compares `|f|` with `max_pull_N`. A zero force
    passes whatever the ratings are, because no rating can be exceeded by no force.

    `unknown_reason` (keyword-only, required) is the reason recorded when the force itself is
    unknown: the caller must name the upstream cause. An unknown rating always gives
    LIMIT_UNKNOWN.
    """
    name, unit = "force_limit", "N"
    push_limit = rating(hw, "max_push_N")
    pull_limit = rating(hw, "max_pull_N")
    if force_N is None:
        return Check(
            name, Outcome.UNASSESSED, None, None, unit, unknown_reason, "required force unknown"
        )
    f = _finite(force_N, "force_N")
    if f == 0.0:
        return Check(name, Outcome.PASS, 0.0, None, unit, None, "no force required")
    kind, limit = ("push", push_limit) if f > 0 else ("pull", pull_limit)
    if limit is None:
        return Check(
            name, Outcome.UNASSESSED, f, None, unit, Reason.LIMIT_UNKNOWN,
            f"{kind} rating unknown",
        )
    if abs(f) <= limit:
        return Check(
            name, Outcome.PASS, f, limit, unit, None,
            f"|force| {abs(f):g} N within {kind} rating {limit:g} N",
        )
    return Check(
        name, Outcome.FAIL, f, limit, unit, Reason.FORCE_LIMIT_EXCEEDED,
        f"|force| {abs(f):g} N exceeds {kind} rating {limit:g} N",
    )


def check_length_range(
    length_m: float | None,
    hw: Hardware | None,
    *,
    unknown_reason: Reason,
) -> Check:
    """Check the actuator length against `min_length_m <= L <= max_length_m`.

    With one bound known, a value that violates it FAILS; otherwise the unknown bound could
    still be violated, so the result is UNASSESSED with LIMIT_UNKNOWN. An unknown length is
    UNASSESSED with `unknown_reason` (keyword-only, required: name the upstream cause).
    """
    name, unit = "length_range", "m"
    lo = rating(hw, "min_length_m")
    hi = rating(hw, "max_length_m")
    if length_m is None:
        return Check(name, Outcome.UNASSESSED, None, None, unit, unknown_reason, "length unknown")
    length = _finite(length_m, "length_m")
    if lo is not None and length < lo:
        return Check(
            name, Outcome.FAIL, length, lo, unit, Reason.LENGTH_OUT_OF_RANGE,
            f"length {length:g} m below minimum {lo:g} m",
        )
    if hi is not None and length > hi:
        return Check(
            name, Outcome.FAIL, length, hi, unit, Reason.LENGTH_OUT_OF_RANGE,
            f"length {length:g} m above maximum {hi:g} m",
        )
    if lo is None or hi is None:
        known = lo if lo is not None else hi
        missing = "maximum" if hi is None else "minimum"
        if lo is None and hi is None:
            missing = "minimum and maximum"
        return Check(
            name, Outcome.UNASSESSED, length, known, unit, Reason.LIMIT_UNKNOWN,
            f"length {missing} unknown",
        )
    nearer = lo if (length - lo) <= (hi - length) else hi
    return Check(
        name, Outcome.PASS, length, nearer, unit, None,
        f"length {length:g} m within {lo:g} to {hi:g} m",
    )


def check_stroke(
    lengths_m: Sequence[float | None],
    hw: Hardware | None,
    *,
    unknown_reason: Reason | None,
) -> Check:
    """Check `max(L) - min(L)` over the poses against the stroke rating.

    Fewer than two lengths is NOT_APPLICABLE (SINGLE_POSE), decided before any unknown is
    looked at: one pose has no stroke, known or not. Otherwise an unknown length is never
    dropped: the check is UNASSESSED with `unknown_reason` (keyword-only, required: name the
    upstream cause) and names the pose index. The reason may be None only when no length is
    unknown; an unknown length with no reason is INVALID_INPUT (as for `check_speed`).
    """
    name, unit = "stroke", "m"
    limit = rating(hw, "stroke_m")
    lengths = list(lengths_m)
    if len(lengths) < _MIN_STROKE_POSES:
        for i, x in enumerate(lengths):
            if x is not None:
                _finite(x, f"lengths_m[{i}]")
        return Check(
            name, Outcome.NOT_APPLICABLE, None, None, unit, Reason.SINGLE_POSE,
            "stroke needs at least two poses",
        )
    unknown = [i for i, x in enumerate(lengths) if x is None]
    if unknown:
        if unknown_reason is None:
            raise GripLabError(
                Reason.INVALID_INPUT, "unknown_reason is required when a length is unknown",
                "unknown_reason",
            )
        which = ", ".join(str(i) for i in unknown)
        return Check(
            name, Outcome.UNASSESSED, None, None, unit, unknown_reason,
            f"length unknown at pose index {which}; stroke cannot be assessed",
        )
    vals = [_finite(x, f"lengths_m[{i}]") for i, x in enumerate(lengths) if x is not None]  # none is None here
    span = max(vals) - min(vals)
    if limit is None:
        return Check(
            name, Outcome.UNASSESSED, span, None, unit, Reason.LIMIT_UNKNOWN,
            "stroke rating unknown",
        )
    if span <= limit + _STROKE_SLACK_M:
        return Check(
            name, Outcome.PASS, span, limit, unit, None,
            f"stroke {span:g} m within rating {limit:g} m",
        )
    return Check(
        name, Outcome.FAIL, span, limit, unit, Reason.STROKE_EXCEEDED,
        f"stroke {span:g} m exceeds rating {limit:g} m",
    )


def check_speed(
    rate_m_per_s: float | None,
    hw: Hardware | None,
    *,
    speed_reason: Reason | None,
) -> Check:
    """Check the largest actuator length rate along a timed path against the speed rating.

    ``rate_m_per_s`` is the summary's `max_length_rate_m_per_s`; `hw.speed_m_per_s` is the rating
    already converted to m/s at parse time. This is a motion-wide check, like `check_stroke`.

    No rate (None) is NOT_APPLICABLE with `speed_reason` (keyword-only, required when there is no rate: the summary's
    own reason, NOT_TIMED, SINGLE_POSE or the failure that stopped the rate), decided before any
    rating is looked at: an untimed motion has no speed to rate. With a rate, an unknown rating
    (no hardware, or `speed_m_per_s` None) is UNASSESSED with LIMIT_UNKNOWN, never PASS. A rate
    over the rating FAILS with SPEED_EXCEEDED at the measured value; nothing is clamped.
    """
    name, unit = "speed", "m/s"
    limit = rating(hw, "speed_m_per_s")
    if rate_m_per_s is None:
        if speed_reason is None:
            raise GripLabError(
                Reason.INVALID_INPUT, "speed_reason is required when no rate is given", "speed_reason"
            )
        return Check(
            name, Outcome.NOT_APPLICABLE, None, None, unit, speed_reason,
            f"no length rate computed ({speed_reason.value})",
        )
    rate = _finite(rate_m_per_s, "rate_m_per_s")
    if limit is None:
        return Check(
            name, Outcome.UNASSESSED, rate, None, unit, Reason.LIMIT_UNKNOWN, "speed rating unknown"
        )
    if rate <= limit + _SPEED_SLACK_M_PER_S:
        return Check(
            name, Outcome.PASS, rate, limit, unit, None,
            f"max length rate {rate:g} m/s within rating {limit:g} m/s",
        )
    return Check(
        name, Outcome.FAIL, rate, limit, unit, Reason.SPEED_EXCEEDED,
        f"max length rate {rate:g} m/s exceeds rating {limit:g} m/s",
    )


def check_residual(
    coordinate: str,
    residual_Nm: float | None,
    tol_Nm: float,
    *,
    unknown_reason: Reason,
) -> Check:
    """`|residual| <= tol` passes; a larger residual fails (the assistance is not delivered).

    An unknown residual is UNASSESSED with `unknown_reason` (keyword-only, required: name the
    upstream cause).
    """
    name, unit = f"residual:{coordinate}", "N·m"
    tol = _finite(tol_Nm, "tol_Nm")
    if tol < 0:
        raise GripLabError(Reason.INVALID_INPUT, f"tol_Nm must be >= 0, got {tol!r}", "tol_Nm")
    if residual_Nm is None:
        return Check(
            name, Outcome.UNASSESSED, None, tol, unit, unknown_reason,
            f"residual at {coordinate} unknown",
        )
    r = _finite(residual_Nm, "residual_Nm")
    if abs(r) <= tol:
        return Check(
            name, Outcome.PASS, r, tol, unit, None,
            f"residual {r:g} N·m within tolerance {tol:g} N·m",
        )
    return Check(
        name, Outcome.FAIL, r, tol, unit, Reason.RESIDUAL_EXCEEDS_TOLERANCE,
        f"residual {r:g} N·m exceeds tolerance {tol:g} N·m",
    )


def check_direction(sol: ForceSolution) -> Check:
    """PASS when the required force is in a direction the actuator can supply.

    FAIL when it cannot: DIRECTION_NOT_ALLOWED, or ZERO_LEVERAGE (the actuator has no leverage
    on the target, so it can supply no force in any direction). Both causes reach the verdict.
    """
    name, unit = "direction", "N"
    value = None if sol.force_N is None else _finite(sol.force_N, "force_N")
    if sol.reason is Reason.ZERO_LEVERAGE and sol.feasibility is Feasibility.INFEASIBLE:
        return Check(
            name, Outcome.FAIL, value, None, unit, Reason.ZERO_LEVERAGE,
            "actuator has no leverage on the target coordinate; no force direction exists",
        )
    if sol.direction is None:
        return Check(
            name, Outcome.UNASSESSED, value, None, unit, sol.reason,
            "force direction unknown",
        )
    if sol.reason is Reason.DIRECTION_NOT_ALLOWED:
        return Check(
            name, Outcome.FAIL, value, None, unit, Reason.DIRECTION_NOT_ALLOWED,
            f"required {sol.direction} not allowed for this actuator",
        )
    if sol.reason is not None:
        return Check(
            name, Outcome.UNASSESSED, value, None, unit, sol.reason,
            f"direction not assessed ({sol.reason.value})",
        )
    return Check(
        name, Outcome.PASS, value, None, unit, None,
        "no force required" if sol.direction == "none" else f"required {sol.direction} is allowed",
    )


def unmodelled_checks() -> list[Check]:
    """One UNASSESSED / NOT_MODELLED check for each physical-review item."""
    return [
        Check(n, Outcome.UNASSESSED, None, None, None, Reason.NOT_MODELLED, f"{n} not modelled")
        for n in UNMODELLED
    ]


def overall_feasibility(checks: Sequence[Check]) -> tuple[Feasibility, tuple[Reason, ...]]:
    """Combine the modelled checks (names in UNMODELLED are ignored).

    Any FAIL gives INFEASIBLE with the fail reasons; else any UNASSESSED gives UNASSESSED with
    those reasons; else FEASIBLE. Reasons are de-duplicated in first-seen order. With nothing
    modelled to judge there is no evidence of feasibility: no checks gives UNASSESSED with
    NOT_MODELLED, and only NOT_APPLICABLE checks gives NOT_APPLICABLE.
    """
    modelled = [c for c in checks if c.name not in UNMODELLED]

    def reasons(outcome: Outcome) -> tuple[Reason, ...]:
        seen: dict[Reason, None] = {}
        for c in modelled:
            if c.outcome is outcome and c.reason is not None:
                seen.setdefault(c.reason)
        return tuple(seen)

    if any(c.outcome is Outcome.FAIL for c in modelled):
        return Feasibility.INFEASIBLE, reasons(Outcome.FAIL)
    if any(c.outcome is Outcome.UNASSESSED for c in modelled):
        return Feasibility.UNASSESSED, reasons(Outcome.UNASSESSED)
    if not modelled:
        return Feasibility.UNASSESSED, (Reason.NOT_MODELLED,)
    if all(c.outcome is Outcome.NOT_APPLICABLE for c in modelled):
        return Feasibility.NOT_APPLICABLE, ()
    return Feasibility.FEASIBLE, ()
