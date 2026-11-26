"""The pipeline: preflight, per-pose demand, reference check, single-joint mounting analysis
for each candidate, and per-pose CSV rows.

Pure Python; it takes a backend and never imports opensim or griplab.osim. For each pose with
a candidate it computes the actuator geometry, solves the single target coordinate, runs the
checks and combines them into a feasibility with its reasons and a verdict that names the
sources. The coupled solver and the multi-pose summaries arrive in later versions.
"""

from __future__ import annotations

import dataclasses

from griplab.core.actuator import actuator_geometry
from griplab.core.backend import KinematicsBackend, unknown_name_error
from griplab.core.case import Candidate, Case, Hardware
from griplab.core.demand import Demand, compute_demand
from griplab.core.feasibility import (
    check_direction,
    check_force_limit,
    check_length_range,
    check_residual,
    overall_feasibility,
    unmodelled_checks,
)
from griplab.core.hashing import normalise_sha256
from griplab.core.solver1d import solve_single_joint
from griplab.core.states import (
    Check,
    Execution,
    Feasibility,
    GripLabError,
    Outcome,
    Reason,
    Source,
)
from griplab.reference import (
    REFERENCE_CHECK_NAME,
    ReferenceRecord,
    compare_to_reference,
    load_reference,
    original_model_sha256,
    reference_applies,
)
from griplab.results import CandidateResult, PoseResult, RunResult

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
        for pose in case.poses:
            run.poses.append(_run_pose(case, backend, pose, reference))
        _log_uncompared_reference(case, backend, run, reference)
        _log_candidate_errors(run)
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
        candidates = _evaluate_candidates(case, backend, pose, demand)
        return PoseResult(
            pose_id=pose.id,
            requested_rad=dict(pose.values_rad),
            actual_rad=actual,
            demand=demand,
            candidates=candidates,
            coupled=None,
            reference_check=check,
            error=None,
            message=None,
        )
    except GripLabError as exc:
        return _pose_error(pose.id, pose.values_rad, actual, exc)


# ------------------------------------------------------------------ candidates

DASH = "—"
_HARDWARE_CHECKS = ("force_limit", "length_range")


def mount_label(source: Source) -> str:
    """How the attachment points are labelled in a verdict. A synthetic mount is never 'computed'."""
    if source is Source.SYNTHETIC_FIXTURE:
        return "synthetic mount"
    return f"mount source {source.value}"


def hardware_label(hw: Hardware | None) -> str:
    if hw is None:
        return "no hardware profile"
    if hw.source == "synthetic_test_only":
        return "synthetic hardware"
    return f"hardware source {hw.source}"


def candidate_reasons(cr: CandidateResult) -> tuple[Reason, ...]:
    """The reasons behind a candidate's feasibility: its error, else the modelled checks'."""
    if cr.error is not None:
        return (cr.error,)
    return overall_feasibility(cr.checks)[1]


def candidate_verdict(
    feasibility: Feasibility, reasons: tuple[Reason, ...], mount: Source, hw: Hardware | None
) -> str:
    """``"feasible — synthetic mount, synthetic hardware"``; reasons go in brackets after the
    feasibility when there are any. The sources are always named."""
    shown = f" [{', '.join(r.value for r in reasons)}]" if reasons else ""
    return f"{feasibility.value}{shown} {DASH} {mount_label(mount)}, {hardware_label(hw)}"


def _without_hardware(check: Check) -> Check:
    """An unknown limit because the case has no hardware at all is MISSING_FIELD, not just
    LIMIT_UNKNOWN. A real result (a zero force passes, an unknown force) is left alone."""
    if check.outcome is Outcome.UNASSESSED and check.reason is Reason.LIMIT_UNKNOWN:
        return dataclasses.replace(
            check, reason=Reason.MISSING_FIELD, message="the case has no hardware profile"
        )
    return check


def _candidate_error(cr: CandidateResult, reason: Reason, message: str) -> CandidateResult:
    cr.error, cr.message = reason, message
    return cr


def _evaluate_candidates(
    case: Case, backend: KinematicsBackend, pose, demand: Demand
) -> list[CandidateResult]:
    """Every candidate at the backend's current pose, each from the same exact state.

    ``actuator_geometry`` moves coordinates and restores through ``set_pose``, which
    re-assembles; on OpenSim the dependent coordinates then drift by about 1e-16 and a plain
    ``set_pose`` of the same pose does not undo that (it assembles from where the last
    candidate left them). So the exact state is saved once and put back before each candidate,
    and again after the last, so neither the candidate order nor the presence of candidates
    changes any number: a candidate's result is bit-identical in any order.
    """
    if not case.candidates:
        return []
    saved = backend.save_state()
    results = []
    try:
        for cand in case.candidates:
            backend.restore_state(saved)
            results.append(_evaluate_candidate(case, backend, pose, demand, cand))
    finally:
        backend.restore_state(saved)
    return results


def _evaluate_candidate(
    case: Case, backend: KinematicsBackend, pose, demand: Demand, cand: Candidate
) -> CandidateResult:
    """One candidate at one pose: geometry, single-joint solution, checks, feasibility.

    A GripLabError is recorded on the candidate (error and message) and the other candidates
    go on. A demand that is unknown (no load, or an unresolved human contribution) still gives
    the geometry, but every demand-dependent check is UNASSESSED with the real upstream cause.
    """
    scope, hw = case.scope, case.hardware
    cr = CandidateResult(candidate_id=cand.id, pose_id=pose.id)
    mount = cand.source
    try:
        targets = tuple(scope.target_coordinates)
        if scope.solver != "single":
            raise GripLabError(
                Reason.UNSUPPORTED_SCOPE,
                f"scope.solver {scope.solver!r} is not available yet; only 'single' is",
                "scope.solver",
            )
        if len(targets) != 1:
            raise GripLabError(Reason.UNSUPPORTED_SCOPE, "use solver: coupled")
        (target,) = targets
        coordinates = backend.independent_coordinates()
        geometry = actuator_geometry(backend, cand, coordinates, targets, case.tolerances, pose.id)
        cr.geometry = geometry
        mount = geometry.source

        tau = demand.assistance_Nm[demand.target_coordinates.index(target)]
        demand_reason = demand.reason or Reason.LOAD_UNKNOWN
        R = geometry.transmission_m_per_rad[geometry.coordinate_order.index(target)]
        sol = solve_single_joint(
            tau, R, cand.allowed_direction, case.tolerances, target, scope.supports,
            unknown_reason=demand_reason,
        )
        cr.solution = sol
        upstream = sol.reason or demand_reason  # the real cause of anything unknown below
        checks = [
            check_direction(sol),
            check_force_limit(sol.force_N, hw, unknown_reason=upstream),
            check_length_range(geometry.length_m, hw, unknown_reason=upstream),
            check_residual(
                target, sol.residual_Nm, case.tolerances.residual_Nm, unknown_reason=upstream
            ),
            geometry.cross_check,
        ]
        if hw is None:
            checks = [_without_hardware(c) if c.name in _HARDWARE_CHECKS else c for c in checks]
        cr.checks = [*checks, *unmodelled_checks()]
        cr.feasibility = overall_feasibility(cr.checks)[0]
    except GripLabError as exc:
        message = exc.message if exc.field is None else f"{exc.message} (field: {exc.field})"
        _candidate_error(cr, exc.reason, message)
        cr.feasibility = Feasibility.UNASSESSED
    cr.reasons = candidate_reasons(cr)
    cr.verdict = candidate_verdict(cr.feasibility, cr.reasons, mount, hw)
    return cr


def _log_candidate_errors(run: RunResult) -> None:
    n = sum(1 for p in run.poses for c in p.candidates if c.error is not None)
    if n:
        run.logs.append(f"{n} candidate evaluation(s) failed (see each candidate's error)")


def _candidate_rows(run: RunResult, input_hash: str, pose: PoseResult) -> list[dict]:
    """Rows for one pose's candidates. ``source`` is the mount's label, never the run's: a
    computed load with a synthetic mount is a synthetic_fixture result. The force row's status
    is the candidate's feasibility, its reason the reasons behind it."""
    declared = {c.id: c for c in run.case.candidates}
    rows: list[dict] = []
    for cr in pose.candidates:

        def row(output, value, unit, status, reason, cr=cr):
            source = cr.geometry.source if cr.geometry is not None else declared[cr.candidate_id].source
            return {
                "case_id": run.case.case_id,
                "candidate_id": cr.candidate_id,
                "pose_id": pose.pose_id,
                "output": output,
                "value": value,
                "unit": unit,
                "status": status,
                "reason": reason,
                "source": source.value,
                "input_sha256": input_hash,
            }

        if cr.error is not None:
            rows.append(row("candidate", None, "", STATUS_FAILED, cr.error.value))
            continue
        sol, geo = cr.solution, cr.geometry
        target = sol.coordinate
        reasons = ", ".join(r.value for r in cr.reasons)
        if sol.force_N is None and not reasons and sol.reason is not None:
            reasons = sol.reason.value
        rows.append(row(f"required_force:{target}", sol.force_N, "N", cr.feasibility.value, reasons))
        rows.append(
            row(f"residual_torque:{target}", sol.residual_Nm, TORQUE_UNIT,
                STATUS_OK if sol.residual_Nm is not None else STATUS_UNASSESSED,
                "" if sol.residual_Nm is not None else (sol.reason or Reason.LOAD_UNKNOWN).value)
        )
        rows.append(row("actuator_length", geo.length_m, "m", STATUS_OK, ""))
        for coord, r in zip(geo.coordinate_order, geo.transmission_m_per_rad, strict=True):
            rows.append(row(f"transmission:{coord}", r, "m/rad", STATUS_OK, ""))
    return rows


# ------------------------------------------------------------------ CSV rows


def per_pose_rows(run: RunResult, input_hash: str) -> list[dict]:
    """One row per output for ``per_pose.csv``: ``write_bundle`` writes them as given.

    Load rows have ``candidate_id`` empty; each candidate adds rows with its id (required force,
    residual torque, actuator length, transmission), labelled with the mount's source. A failed pose gets a single ``pose`` row with a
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
        rows.extend(_candidate_rows(run, input_hash, pose))
    return rows
