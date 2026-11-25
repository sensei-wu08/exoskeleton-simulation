"""The load-only pipeline: preflight, per-pose demand, reference check, per-pose CSV rows.

Pure Python; it takes a backend and never imports opensim or griplab.osim. Candidates are not
evaluated yet (later versions extend the pose loop), and the run says so in its logs.
"""

from __future__ import annotations

from griplab.core.backend import KinematicsBackend, unknown_name_error
from griplab.core.case import Case
from griplab.core.demand import compute_demand
from griplab.core.hashing import normalise_sha256
from griplab.core.states import Execution, GripLabError, Reason, Source
from griplab.reference import (
    REFERENCE_CHECK_NAME,
    ReferenceRecord,
    compare_to_reference,
    load_reference,
    original_model_sha256,
    reference_applies,
)
from griplab.results import PoseResult, RunResult

TORQUE_UNIT = "N·m"
STATUS_OK = "ok"
STATUS_UNASSESSED = "unassessed"
STATUS_FAILED = "failed"


# ------------------------------------------------------------------ preflight


def _check_body(backend: KinematicsBackend, name: str, kind: str, field: str, extra=()) -> None:
    if name in extra or backend.has_body(name):
        return
    known = (*extra, *backend.body_names())
    err = unknown_name_error(Reason.BODY_NOT_FOUND, kind, name, known)
    raise GripLabError(err.reason, err.message, field)


def _check_coordinates(backend: KinematicsBackend, names: tuple[str, ...], field: str) -> None:
    independent = set(backend.independent_coordinates())
    for name in names:
        if name in independent:
            continue
        try:
            backend.coordinate_range(name)  # raises COORDINATE_NOT_FOUND for an unknown name
        except GripLabError as exc:
            raise GripLabError(exc.reason, exc.message, field) from None
        raise GripLabError(
            Reason.DEPENDENT_COORDINATE,
            f"{name!r} is a dependent (constrained) coordinate; it cannot be used independently",
            field,
        )


def preflight(case: Case, backend: KinematicsBackend) -> None:
    """Check every name in the case against the backend before any pose runs.

    Raises GripLabError (BODY_NOT_FOUND, COORDINATE_NOT_FOUND or DEPENDENT_COORDINATE), so a
    typo fails once, up front, instead of failing every pose one by one.
    """
    load = case.load
    if load is not None:
        _check_body(backend, load.body, "body", "load.body")
        if load.force_frame != "ground":
            _check_body(backend, load.force_frame, "force frame", "load.force_frame", ("ground",))
    for i, cand in enumerate(case.candidates):
        _check_body(backend, cand.a.body, "body", f"candidates[{i}].a.body")
        _check_body(backend, cand.b.body, "body", f"candidates[{i}].b.body")
    _check_coordinates(backend, tuple(case.scope.demand_coordinates), "scope.demand_coordinates")
    _check_coordinates(backend, tuple(case.scope.target_coordinates), "scope.target_coordinates")


# ------------------------------------------------------------------ reference


def resolve_reference(case: Case) -> ReferenceRecord | None:
    """The preserved reference record when the case declares ``model.reference_sha256``, else None.

    ``model.reference_sha256`` is the hash of the model the reference was produced on (the
    lead's original ``wrist.osim``, recorded in ``reference/first-case/wrist-model-manifest.json``).
    It must equal that recorded hash, else GripLabError(INVALID_INPUT, field
    ``model.reference_sha256``) before any pose runs. It is not the hash of the reference file;
    the record's own ``file_sha256`` goes into the report.
    """
    if case.model.reference_sha256 is None:
        return None
    declared = normalise_sha256(case.model.reference_sha256)
    expected = original_model_sha256()
    if declared != expected:
        raise GripLabError(
            Reason.INVALID_INPUT,
            f"model.reference_sha256 {declared} is not the original model the preserved reference "
            f"was produced on ({expected})",
            "model.reference_sha256",
        )
    return load_reference()


# ------------------------------------------------------------------ run


def _pose_error(pose_id: str, requested: dict, actual: dict | None, exc: GripLabError) -> PoseResult:
    message = exc.message if exc.field is None else f"{exc.message} (field: {exc.field})"
    return PoseResult(
        pose_id=pose_id,
        requested_rad=dict(requested),
        actual_rad=actual,
        demand=None,
        candidates=[],
        coupled=None,
        reference_check=None,
        error=exc.reason,
        message=message,
    )


def run_pipeline(
    case: Case, backend: KinematicsBackend, reference: ReferenceRecord | None = None
) -> RunResult:
    """Run the load-only pipeline: preflight, then one demand per pose.

    A GripLabError in preflight propagates (nothing ran, the CLI exits 2). A GripLabError in a
    pose is recorded on that pose and the loop continues (the run stays COMPLETED, and
    ``partial`` shows it). Every pose failing, an unexpected exception or Ctrl-C give FAILED;
    poses finished before that are kept. ``reference`` defaults to ``resolve_reference(case)``.
    """
    run = RunResult(
        case=case,
        source=backend.source,
        execution=Execution.RUNNING,
        poses=[],
        summaries=[],
        comparison=None,
        logs=[],
    )
    try:
        if reference is None:
            reference = resolve_reference(case)
        preflight(case, backend)
        if case.candidates:
            run.logs.append(
                f"{len(case.candidates)} candidate(s) not evaluated: "
                "candidate evaluation arrives in a later version"
            )
        for pose in case.poses:
            run.poses.append(_run_pose(case, backend, pose, reference))
        _log_uncompared_reference(case, backend, run, reference)
        if run.poses and run.n_failed_poses == len(run.poses):
            run.execution = Execution.FAILED
            run.logs.append(f"every pose failed ({run.n_failed_poses} of {len(run.poses)})")
        else:
            run.execution = Execution.COMPLETED
    except GripLabError:
        raise
    except KeyboardInterrupt:
        run.execution = Execution.FAILED
        run.logs.append(Reason.CANCELLED.value)
        _log_poses_not_run(case, run)
    except Exception as exc:
        run.execution = Execution.FAILED
        run.logs.append(f"unexpected error: {type(exc).__name__}: {exc}")
        _log_poses_not_run(case, run)
    return run


def _log_poses_not_run(case: Case, run: RunResult) -> None:
    """Name the poses that have no result because the run stopped early."""
    missing = [p.id for p in case.poses[len(run.poses):]]
    if missing:
        run.logs.append(f"poses not run: {', '.join(missing)}")


def _log_uncompared_reference(
    case: Case, backend: KinematicsBackend, run: RunResult, reference: ReferenceRecord | None
) -> None:
    """Say why a declared reference produced no check on any pose."""
    if case.model.reference_sha256 is None or any(p.reference_check is not None for p in run.poses):
        return
    if backend.source is not Source.COMPUTED:
        why = f"backend source is {backend.source.value}, not computed"
    elif reference is not None and any(
        reference_applies(case, pose, reference, backend.source) for pose in case.poses
    ):
        why = "the matching pose(s) failed"  # a matching pose exists, but none got a check
    else:
        why = "no pose matches the reference case exactly"
    run.logs.append(f"reference declared but not compared: {why}")


def _run_pose(case, backend, pose, reference: ReferenceRecord | None) -> PoseResult:
    actual = None
    try:
        actual = backend.set_pose(pose.values_rad)
        demand = compute_demand(backend, case.load, case.scope, case.tolerances)
        check = None
        if reference is not None and reference_applies(case, pose, reference, backend.source):
            check = compare_to_reference(demand, reference)
        return PoseResult(
            pose_id=pose.id,
            requested_rad=dict(pose.values_rad),
            actual_rad=actual,
            demand=demand,
            candidates=[],
            coupled=None,
            reference_check=check,
            error=None,
            message=None,
        )
    except GripLabError as exc:
        return _pose_error(pose.id, pose.values_rad, actual, exc)


# ------------------------------------------------------------------ CSV rows


def per_pose_rows(run: RunResult, input_hash: str) -> list[dict]:
    """One row per output for ``per_pose.csv``: ``write_bundle`` writes them as given.

    Load-only rows have ``candidate_id`` empty. A failed pose gets a single ``pose`` row with a
    null value, status ``failed`` and its reason. An unknown value is null with status
    ``unassessed`` and a reason (never 0). A pose with a reference check also gets one
    ``reference_regression`` row (max abs difference) so a mismatch is visible in the CSV. The
    difference is computed by this run, so the row carries the run's source; the report's
    ``reference_comparison`` block keeps ``source: "reference"`` for the reference record.
    """
    case_id = run.case.case_id
    source = run.source.value

    def row(pose_id, output, value, unit, status, reason):
        return {
            "case_id": case_id,
            "candidate_id": "",
            "pose_id": pose_id,
            "output": output,
            "value": value,
            "unit": unit,
            "status": status,
            "reason": reason,
            "source": source,
            "input_sha256": input_hash,
        }

    rows: list[dict] = []
    for pose in run.poses:
        if pose.error is not None:
            rows.append(row(pose.pose_id, "pose", None, "", STATUS_FAILED, pose.error.value))
            continue
        demand = pose.demand
        # Each unknown gets its own reason. Holding torques are unknown only without a load;
        # an unknown assistance target is the same cause when there is no load, otherwise the
        # human contribution is missing.
        holding_known = demand.holding_Nm is not None
        for i, coord in enumerate(demand.coordinate_order):
            value = demand.holding_Nm[i] if holding_known else None
            rows.append(
                row(pose.pose_id, f"holding_torque:{coord}", value, TORQUE_UNIT,
                    STATUS_OK if value is not None else STATUS_UNASSESSED,
                    "" if value is not None else Reason.LOAD_UNKNOWN.value)
            )
        assistance_reason = (
            Reason.ASSISTANCE_UNRESOLVED if holding_known else Reason.LOAD_UNKNOWN
        ).value
        for coord, value in zip(demand.target_coordinates, demand.assistance_Nm):
            rows.append(
                row(pose.pose_id, f"assistance_target:{coord}", value, TORQUE_UNIT,
                    STATUS_OK if value is not None else STATUS_UNASSESSED,
                    "" if value is not None else assistance_reason)
            )
        check = pose.reference_check
        if check is not None:
            rows.append(
                row(pose.pose_id, REFERENCE_CHECK_NAME, check.value, TORQUE_UNIT,
                    check.outcome.value, check.reason.value if check.reason else "")
            )
    return rows
