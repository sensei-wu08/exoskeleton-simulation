"""Result states, reason codes and the shared error type. Pure Python; no opensim."""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum


class Execution(StrEnum):
    NOT_RUN = "not_run"
    RUNNING = "running"
    COMPLETED = "completed"
    FAILED = "failed"


class Outcome(StrEnum):
    PASS = "pass"
    FAIL = "fail"
    UNASSESSED = "unassessed"
    NOT_APPLICABLE = "not_applicable"


class Feasibility(StrEnum):
    UNASSESSED = "unassessed"
    FEASIBLE = "feasible"
    INFEASIBLE = "infeasible"
    NOT_APPLICABLE = "not_applicable"


class Source(StrEnum):
    COMPUTED = "computed"
    REFERENCE = "reference"
    SYNTHETIC_FIXTURE = "synthetic_fixture"


class Reason(StrEnum):
    INVALID_INPUT = "invalid_input"
    MISSING_FIELD = "missing_field"
    NON_FINITE = "non_finite"
    UNIT_UNKNOWN = "unit_unknown"
    FRAME_UNSUPPORTED = "frame_unsupported"
    MODEL_NOT_FOUND = "model_not_found"
    MODEL_PARSE_ERROR = "model_parse_error"
    MODEL_HASH_MISMATCH = "model_hash_mismatch"
    OPENSIM_VERSION_MISMATCH = "opensim_version_mismatch"
    BODY_NOT_FOUND = "body_not_found"
    COORDINATE_NOT_FOUND = "coordinate_not_found"
    DEPENDENT_COORDINATE = "dependent_coordinate"
    ASSEMBLY_MISMATCH = "assembly_mismatch"
    STEP_CHECK_FAILED = "step_check_failed"
    LOAD_UNKNOWN = "load_unknown"
    ASSISTANCE_UNRESOLVED = "assistance_unresolved"
    SAME_BODY = "same_body"
    COINCIDENT_ENDPOINTS = "coincident_endpoints"
    NO_TRANSMISSION = "no_transmission"
    ZERO_LEVERAGE = "zero_leverage"
    NON_TARGET_TORQUE = "non_target_torque"
    FORCE_DIRECTION_CHANGE = "force_direction_change"
    DIRECTION_NOT_ALLOWED = "direction_not_allowed"
    FORCE_LIMIT_EXCEEDED = "force_limit_exceeded"
    LENGTH_OUT_OF_RANGE = "length_out_of_range"
    STROKE_EXCEEDED = "stroke_exceeded"
    SPEED_EXCEEDED = "speed_exceeded"
    RESIDUAL_EXCEEDS_TOLERANCE = "residual_exceeds_tolerance"
    LIMIT_UNKNOWN = "limit_unknown"
    SINGLE_POSE = "single_pose"
    NOT_TIMED = "not_timed"
    NOT_MODELLED = "not_modelled"
    RANK_DEFICIENT = "rank_deficient"
    UNDER_ACTUATED = "under_actuated"
    OVER_ACTUATED = "over_actuated"
    NON_UNIQUE = "non_unique"
    APPROXIMATE_ONLY = "approximate_only"
    SOLVER_FAILED = "solver_failed"
    UNSUPPORTED_SCOPE = "unsupported_scope"
    OUTPUT_EXISTS = "output_exists"
    REFERENCE_MISMATCH = "reference_mismatch"
    CANCELLED = "cancelled"
    INTERNAL_INCONSISTENCY = "internal_inconsistency"


@dataclass(frozen=True)
class Check:
    name: str
    outcome: Outcome
    value: float | None = None
    threshold: float | None = None
    unit: str | None = None
    reason: Reason | None = None
    message: str | None = None


class GripLabError(Exception):
    def __init__(self, reason: Reason, message: str, field: str | None = None):
        super().__init__(message)
        self.reason = reason
        self.message = message
        self.field = field

    def __reduce__(self):
        # Exception.args is (message,), so the default unpickle would call GripLabError(message).
        return (self.__class__, (self.reason, self.message, self.field))


# Status of a coupled (multi-actuator) solution. Defined here, below both core/multijoint.py
# (which re-exports them) and core/sweep.py (which multijoint imports), so neither needs the other.
STATUS_EXACT = "exact"
STATUS_APPROXIMATE = "approximate"
STATUS_UNASSESSED = "unassessed"
