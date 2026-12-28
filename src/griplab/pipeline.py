"""The pipeline: preflight, per-pose demand, reference check, single-joint mounting analysis
for each candidate, and per-pose CSV rows.

Pure Python; it takes a backend and never imports opensim or griplab.osim. For each pose with
a candidate it computes the actuator geometry, solves the single target coordinate, runs the
checks and combines them into a feasibility with its reasons and a verdict that names the
sources. After the poses it adds one ``CandidateSummary`` per candidate over the whole pose set
(``core.sweep``) and a feasibility-filtered ``Comparison`` of them (``core.compare``).

With ``scope.solver == "coupled"`` the candidates of a pose are one set of actuators: their
geometries are computed one by one (each candidate keeps its geometry and any error), then one
``core.multijoint`` solve gives the joint answer, ``PoseResult.coupled``. The candidates are not
alternatives, so a coupled run makes no summaries and no comparison.
"""

from __future__ import annotations

import dataclasses
import importlib

from griplab.core.actuator import actuator_geometry
from griplab.core.backend import KinematicsBackend, unknown_name_error
from griplab.core.case import Candidate, Case, Hardware
from griplab.core.compare import compare_candidates
from griplab.core.demand import (
    Demand,
    compute_demand,
    validate_demand_coordinates,
    validate_load_inputs,
)
from griplab.core.feasibility import (
    check_direction,
    check_force_limit,
    check_length_range,
    check_residual,
    cross_check_for_feasibility,
    overall_feasibility,
    unmodelled_checks,
    without_hardware,
)
from griplab.core.hashing import normalise_sha256
from griplab.core.multijoint import (
    STATUS_EXACT,
    CoupledSolution,
    coupled_direction_changes,
    coupled_geometry,
    evaluate_coupled,
    force_bounds,
    solve_coupled,
    transmission_matrix,
    unassessed_solution,
    unassigned_demand,
    with_checks,
)
from griplab.core.multijoint import (
    STATUS_UNASSESSED as SOLUTION_UNASSESSED,  # pipeline's own STATUS_UNASSESSED labels a row
)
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
from griplab.core.sweep import STATUS_OK, coupled_motion_checks, summarise_run, weakest_source
from griplab.reference import (
    REFERENCE_CHECK_NAME,
    ReferenceRecord,
    compare_to_reference,
    load_reference,
    original_model_sha256,
    reference_applies,
)
from griplab.results import MOTION_CHECKS_STEP, CandidateResult, PoseResult, RunResult

TORQUE_UNIT = "N·m"
STATUS_UNASSESSED = "unassessed"
STATUS_FAILED = "failed"

COUPLED_CANDIDATE_NOTE = "solved as a coupled set; see coupled"
COUPLED_NOT_COMPARED = "coupled solver: candidates are solved together, not compared"


# ------------------------------------------------------------------ preflight


def _check_candidate_body(backend: KinematicsBackend, name: str, field: str) -> None:
    if backend.has_body(name):
        return
    err = unknown_name_error(Reason.BODY_NOT_FOUND, "body", name, backend.body_names())
    raise GripLabError(err.reason, err.message, field)


def _check_pose_coordinate_names(case: Case, backend: KinematicsBackend) -> None:
    """Every coordinate a pose names must be a known, independent coordinate.

    Only the names: an omitted coordinate or an out-of-range value belongs to one pose and stays a
    per-pose failure, so the good poses of a partial sweep are kept. ``case.poses`` already holds
    the expanded sweep poses, and a varied coordinate must be one the base pose lists, so a bad
    name always shows first in an explicit pose.
    """
    independent = set(backend.independent_coordinates())
    for i, pose in enumerate(case.poses):
        for name in pose.values_rad:
            if name in independent:
                continue
            field = f"poses[{i}].values.{name}"
            try:
                backend.coordinate_range(name)  # raises COORDINATE_NOT_FOUND for an unknown name
            except GripLabError as exc:
                raise GripLabError(exc.reason, exc.message, field) from None
            # known to the model but not independent
            raise GripLabError(
                Reason.DEPENDENT_COORDINATE,
                f"{name!r} is a dependent (constrained) coordinate; a pose sets only independent "
                "coordinates",
                field,
            )


def preflight(case: Case, backend: KinematicsBackend) -> None:
    """Check every name in the case against the backend before any pose runs.

    Raises GripLabError (BODY_NOT_FOUND, COORDINATE_NOT_FOUND, DEPENDENT_COORDINATE or, for a
    load on ground, INVALID_INPUT), so a typo fails once, up front, instead of failing every
    pose one by one. The load and demand-coordinate checks are the demand module's own
    (``validate_load_inputs``, ``validate_demand_coordinates``), so each has one message. The
    coordinate names in every pose are checked too (field ``poses[i].values.<name>``).
    """
    if case.load is not None:
        validate_load_inputs(backend, case.load)
    for i, cand in enumerate(case.candidates):
        _check_candidate_body(backend, cand.a.body, f"candidates[{i}].a.body")
        _check_candidate_body(backend, cand.b.body, f"candidates[{i}].b.body")
    validate_demand_coordinates(backend, tuple(case.scope.demand_coordinates))
    _check_pose_coordinate_names(case, backend)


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
    """Run the pipeline: preflight, then one demand per pose.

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
        if case.scope.solver == "coupled":
            # A missing SciPy must fail the run here: the solver would report every pose as unsolved.
            importlib.import_module("scipy.optimize")
        for pose in case.poses:
            run.poses.append(_run_pose(case, backend, pose, reference))
        run.reference_uncompared = _log_uncompared_reference(case, backend, run, reference)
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
    if case.scope.solver == "coupled":
        # Candidates are solved together, not compared: a set's members cannot be ranked against
        # each other. Recorded as not applicable (with the reason), never as a failure, and set
        # before the empty-summaries check below so the run never reads as a post-processing error.
        run.summaries, run.comparison = [], None
        run.post_processing_not_applicable = {
            "summaries": COUPLED_NOT_COMPARED, "comparison": COUPLED_NOT_COMPARED,
        }
        if not case.candidates:
            run.logs.append("coupled solver: no candidates, nothing solved")
        # Stroke and speed need the whole motion, so they are built once every pose has run and
        # attached to every pose of a sweep: each actuator's length range over all of the case's
        # poses (a failed or unreached pose leaves it unassessed, never passed) and its speed along
        # a timed coordinated path. A pose is feasible only when these pass too.
        _add_coupled_motion_checks(run)
        # Every solver reports where an actuator's force changes direction along a sweep, even
        # though nothing is ranked.
        run.coupled_warnings = list(coupled_direction_changes([p.coupled for p in run.poses]))
        if run.coupled_warnings:
            run.logs.append(
                f"coupled: {len(run.coupled_warnings)} actuator force direction change(s) between "
                "poses; see coupled_warnings"
            )
        return run
    # Over every pose of the case: a pose that failed or was never reached is an errored
    # placeholder, so a candidate is never summarised on its successful poses alone.
    # Guarded like the comparison below: finished poses are never lost to a summary problem. A
    # GripLabError is a refused input; any other exception is a bug, and the log says so.
    try:
        run.summaries = summarise_run(run)
    except GripLabError as exc:
        run.summaries = []
        run.logs.append(f"summaries not made: {exc.message}")
        run.post_processing["summaries"] = exc.message.strip() or exc.reason.value
    except Exception as exc:
        run.summaries = []
        reason = f"unexpected error: {type(exc).__name__}: {exc}"
        run.logs.append(f"summaries not made: {reason}")
        run.post_processing["summaries"] = reason
    if case.candidates and not run.summaries and "summaries" not in run.post_processing:
        # summarise_run gives one summary per candidate, so an empty list here is a failure too.
        run.logs.append("summaries not made: no summaries produced")
        run.post_processing["summaries"] = "no summaries produced"
    # One honest ranking of the tested candidates (feasible ones only); None with nothing to rank.
    run.comparison = None
    if "summaries" in run.post_processing:
        # Nothing to compare because the summaries are missing: not an empty case, a failure.
        run.post_processing["comparison"] = "summaries were not made"
    elif run.summaries:
        try:
            run.comparison = compare_candidates(run.summaries)
        except GripLabError as exc:  # a refused comparison never costs the run its results
            run.logs.append(f"comparison not made: {exc.message}")
            run.post_processing["comparison"] = exc.message.strip() or exc.reason.value
        except Exception as exc:  # any other exception is a bug: say so, keep the run
            reason = f"unexpected error: {type(exc).__name__}: {exc}"
            run.logs.append(f"comparison not made: {reason}")
            run.post_processing["comparison"] = reason
    return run


def _log_poses_not_run(case: Case, run: RunResult) -> None:
    """Name the poses that have no result because the run stopped early."""
    missing = [p.id for p in case.poses[len(run.poses):]]
    if missing:
        run.logs.append(f"poses not run: {', '.join(missing)}")


def _log_uncompared_reference(
    case: Case, backend: KinematicsBackend, run: RunResult, reference: ReferenceRecord | None
) -> str | None:
    """Say why a declared reference produced no check on any pose, and return that reason.

    Returns None when no reference is declared or some pose has a check. The return value is the
    single source of truth for "declared but not compared": the CLI head line reads it from
    ``RunResult.reference_uncompared`` instead of re-deriving the condition.
    """
    if case.model.reference_sha256 is None or any(p.reference_check is not None for p in run.poses):
        return None
    if backend.source is not Source.COMPUTED:
        why = f"backend source is {backend.source.value}, not computed"
    elif reference is not None and any(
        reference_applies(case, pose, reference, backend.source) for pose in case.poses
    ):
        why = "the matching pose(s) failed"  # a matching pose exists, but none got a check
    else:
        why = "no pose matches the reference case exactly"
    run.logs.append(f"reference declared but not compared: {why}")
    return why


def _run_pose(case, backend, pose, reference: ReferenceRecord | None) -> PoseResult:
    actual = None
    try:
        actual = backend.set_pose(pose.values_rad)
        demand = compute_demand(backend, case.load, case.scope, case.tolerances)
        check = None
        if reference is not None and reference_applies(case, pose, reference, backend.source):
            check = compare_to_reference(demand, reference)
        coupled = None
        if case.scope.solver == "coupled":
            candidates = _evaluate_candidates(case, backend, pose, demand, _coupled_candidate)
            coupled = _solve_pose_coupled(case, backend, pose, demand, candidates)
        else:
            candidates = _evaluate_candidates(case, backend, pose, demand)
        return PoseResult(
            pose_id=pose.id,
            requested_rad=dict(pose.values_rad),
            actual_rad=actual,
            demand=demand,
            candidates=candidates,
            coupled=coupled,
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
    if hardware_is_synthetic(hw):
        return "synthetic hardware"
    return f"hardware source {hw.source}"


def hardware_is_synthetic(hw: Hardware | None) -> bool:
    """True for a placeholder hardware profile: its source is ``synthetic_test_only`` (or any
    other ``synthetic...`` value, in any letter case). Its ratings are invented, so a result
    judged against them is not a computed result however the mount and the load were obtained. A profile with any
    other source string is not flagged; there is no list of trusted sources yet."""
    return hw is not None and hw.source.lower().startswith("synthetic")


def feasibility_source(mount: Source, hw: Hardware | None) -> Source:
    """The source to print next to a feasibility: the weaker of the mount and the hardware.

    Weakest first: ``synthetic_fixture`` (a synthetic mount or synthetic hardware), then the
    mount's own source. With synthetic hardware the answer is ``synthetic_fixture`` even for a
    computed mount, so a feasibility judged against placeholder ratings is never labelled
    ``computed``. (The CSV rows that carry it are the required-force rows, whose status is the
    feasibility; geometry rows keep the mount's own source.)"""
    return Source.SYNTHETIC_FIXTURE if hardware_is_synthetic(hw) else mount


_CROSS_CHECK = "transmission_vs_dLdq"


def _check_reasons(checks) -> tuple[Reason, ...]:
    """The modelled checks' reasons. An infeasible verdict lists its fail reasons, then the reason
    of any ``unassessed`` R-versus-dL/dq cross-check (single joint ``transmission_vs_dLdq``,
    coupled ``transmission_vs_dLdq:<id>``): the failing force was computed from a leverage griplab
    does not trust, and the verdict line and ``per_pose.csv`` must say so."""
    feasibility, reasons = overall_feasibility(checks)
    if feasibility is not Feasibility.INFEASIBLE:
        return reasons
    seen = dict.fromkeys(reasons)
    for c in checks:
        is_cross_check = c.name == _CROSS_CHECK or c.name.startswith(f"{_CROSS_CHECK}:")
        if is_cross_check and c.outcome is Outcome.UNASSESSED and c.reason is not None:
            seen.setdefault(c.reason)
    return tuple(seen)


def candidate_reasons(cr: CandidateResult) -> tuple[Reason, ...]:
    """The reasons behind a candidate's feasibility: its error, else the modelled checks'."""
    if cr.error is not None:
        return (cr.error,)
    return _check_reasons(cr.checks)


def candidate_verdict(
    feasibility: Feasibility, reasons: tuple[Reason, ...], mount: Source, hw: Hardware | None
) -> str:
    """``"feasible — synthetic mount, synthetic hardware"``; reasons go in brackets after the
    feasibility when there are any. The sources are always named."""
    shown = f" [{', '.join(r.value for r in reasons)}]" if reasons else ""
    return f"{feasibility.value}{shown} {DASH} {mount_label(mount)}, {hardware_label(hw)}"


def _candidate_error(cr: CandidateResult, reason: Reason, message: str) -> CandidateResult:
    cr.error, cr.message = reason, message
    return cr


def _evaluate_candidates(
    case: Case, backend: KinematicsBackend, pose, demand: Demand, evaluate=None
) -> list[CandidateResult]:
    """Every candidate at the backend's current pose, each from the same exact state.

    ``actuator_geometry`` moves coordinates and restores through ``set_pose``, which
    re-assembles; on OpenSim the dependent coordinates then drift by about 1e-16 and a plain
    ``set_pose`` of the same pose does not undo that (it assembles from where the last
    candidate left them). So the exact state is saved once and put back before each candidate,
    and again after the last.

    What this guarantees: a candidate's endpoint positions, length and direction are
    bit-identical in any candidate order, and the presence of candidates does not change the
    next pose's starting state. What it does not: the transmission is equal across orders only
    to about 1e-8 m/rad on OpenSim, because its assembler keeps internal state that shifts the
    finite differences (observed ~2e-9 on the coupled wrist coordinates).

    A failing final restore never masks an error already propagating: it is attached to that
    error with ``add_note``. Without one, the restore failure itself is raised.
    """
    if not case.candidates:
        return []
    evaluate = evaluate or _evaluate_candidate  # ``_coupled_candidate`` for a coupled run
    saved = backend.save_state()
    results = []
    try:
        for cand in case.candidates:
            backend.restore_state(saved)
            results.append(evaluate(case, backend, pose, demand, cand))
    except BaseException as original:
        try:
            backend.restore_state(saved)
        except Exception as restore_err:
            original.add_note(f"additionally, restoring the saved state failed: {restore_err}")
        raise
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
        # parse_case guarantees solver == "single" and exactly one target here (a coupled run
        # goes through _coupled_candidate).
        assert len(targets) == 1, (
            "parse_case guarantees one target for a single-solver run with candidates"
        )
        (target,) = targets
        coordinates = backend.independent_coordinates()
        geometry = actuator_geometry(backend, cand, coordinates, targets, case.tolerances, pose.id)
        cr.geometry = geometry
        mount = geometry.source

        tau = demand.assistance_Nm[demand.target_coordinates.index(target)]
        if tau is None and demand.reason is None:
            raise AssertionError("an unknown assistance target must carry the demand's reason")
        R = geometry.transmission_m_per_rad[geometry.coordinate_order.index(target)]
        sol = solve_single_joint(
            tau, R, cand.allowed_direction, case.tolerances, target, scope.supports,
            unknown_reason=demand.reason,  # read only when tau is None, and then it is set
        )
        cr.solution = sol
        # The real cause of anything unknown below. It is read only when something is unknown,
        # and then the solver's reason (zero leverage, unknown demand) or the demand's is set.
        upstream = sol.reason or demand.reason
        checks = [
            check_direction(sol),
            check_force_limit(sol.force_N, hw, unknown_reason=upstream),
            check_length_range(geometry.length_m, hw, unknown_reason=upstream),
            check_residual(
                target, sol.residual_Nm, case.tolerances.residual_Nm, unknown_reason=upstream
            ),
            cross_check_for_feasibility(geometry.cross_check),
        ]
        checks = [without_hardware(c, hw) if c.name in _HARDWARE_CHECKS else c for c in checks]
        cr.checks = [*checks, *unmodelled_checks()]
        cr.feasibility = overall_feasibility(cr.checks)[0]
    except GripLabError as exc:
        message = exc.message if exc.field is None else f"{exc.message} (field: {exc.field})"
        _candidate_error(cr, exc.reason, message)
        cr.feasibility = Feasibility.UNASSESSED
        # The error may come before any geometry, so `mount` can still be the declared source.
        # No result claims more than the backend had: take the weaker of the two.
        mount = weakest_source((mount, backend.source))
    cr.reasons = candidate_reasons(cr)
    cr.source = mount if cr.error is not None else feasibility_source(mount, hw)
    cr.verdict = candidate_verdict(cr.feasibility, cr.reasons, mount, hw)
    return cr


def _coupled_candidate(
    case: Case, backend: KinematicsBackend, pose, demand: Demand, cand: Candidate
) -> CandidateResult:
    """One candidate of a coupled set at one pose: its geometry only.

    ``demand`` is unused; it is kept so the function matches ``_evaluate_candidate``'s callback
    signature.

    The solution and the verdict belong to the set (``PoseResult.coupled``), so the candidate
    has no solution, no checks and the feasibility NOT_APPLICABLE with the reason text
    ``COUPLED_CANDIDATE_NOTE``: in a coupled run the candidates are not alternatives, and the verdict
    belongs to the set. A candidate's own error is kept, as in the
    single-joint path. Zero-leverage warnings are judged per actuator against all targets, not
    per target (``coupled_geometry``); the geometry is computed over every independent
    coordinate, so torque on coordinates outside the scope is seen.
    """
    hw = case.hardware
    cr = CandidateResult(candidate_id=cand.id, pose_id=pose.id, feasibility=Feasibility.NOT_APPLICABLE)
    # (An errored candidate becomes UNASSESSED below, as in the single path.)
    mount = cand.source
    try:
        targets = tuple(case.scope.target_coordinates)
        geometry = actuator_geometry(
            backend, cand, backend.independent_coordinates(), targets, case.tolerances, pose.id
        )
        cr.geometry = coupled_geometry(geometry, targets, case.tolerances)
        mount = geometry.source
        cr.message = COUPLED_CANDIDATE_NOTE
    except GripLabError as exc:
        message = exc.message if exc.field is None else f"{exc.message} (field: {exc.field})"
        _candidate_error(cr, exc.reason, message)
        cr.feasibility = Feasibility.UNASSESSED
        mount = weakest_source((mount, backend.source))
    cr.reasons = (cr.error,) if cr.error is not None else ()
    cr.source = mount if cr.error is not None else feasibility_source(mount, hw)
    shown = f" [{cr.error.value}]" if cr.error is not None else ""
    note = f" {DASH} {cr.message}" if cr.error is None else ""
    cr.verdict = (
        f"{cr.feasibility.value}{shown}{note} {DASH} {mount_label(mount)}, {hardware_label(hw)}"
    )
    return cr


def _solve_pose_coupled(
    case: Case, backend: KinematicsBackend, pose, demand: Demand, results: list[CandidateResult]
) -> CoupledSolution | None:
    """The joint answer for one pose: rows are the target coordinates (``scope.target_coordinates``
    order, the order of ``demand.assistance_Nm``), columns are the candidates in case order.

    No candidates: ``None`` (the run logs it). If any candidate's geometry failed, the set is not
    solved on the survivors (a subset is a different problem): ``unassessed``, forces ``None``,
    the candidate errors in the diagnostics and the actuator ids in the message.

    The checks here are this pose's own. A sweep's stroke and speed need every pose, so
    ``run_pipeline`` adds them after the last pose (``_add_coupled_motion_checks``).
    """
    if not results:
        return None
    scope, hw, tol = case.scope, case.hardware, case.tolerances
    targets = tuple(demand.target_coordinates)
    ids = tuple(cr.candidate_id for cr in results)
    # The weakest of every candidate's mount and the hardware (each cr.source already is); an
    # errored candidate carries the weaker of its declared mount and the backend.
    source = weakest_source(cr.source for cr in results)
    nontarget = tuple(c for c in backend.independent_coordinates() if c not in targets)
    unassigned = unassigned_demand(demand, scope)

    failed = [cr for cr in results if cr.error is not None]
    if failed:
        causes = tuple(dict.fromkeys(cr.error for cr in failed))
        why = "; ".join(f"{cr.candidate_id!r}: {cr.error.value}" for cr in failed)
        sol = unassessed_solution(
            pose.id, targets, ids, causes,
            f"not solved at {pose.id}: geometry failed for actuator(s) {why}; "
            "solving the remaining actuators alone would be a different problem",
        )
        sol = dataclasses.replace(
            sol, support_torque_Nm={c: None for c in nontarget}, unassigned_demand_Nm=unassigned
        )
        return dataclasses.replace(sol, source=source)

    geometries = [cr.geometry for cr in results]
    R = transmission_matrix(geometries, targets)
    R_nontarget = transmission_matrix(geometries, nontarget)
    bounds = [force_bounds(c, hw) for c in case.candidates]
    sol = solve_coupled(pose.id, R, demand.assistance_Nm, bounds, targets, ids, tol)
    if (
        sol.status == SOLUTION_UNASSESSED
        and sol.diagnostics[:1] == (Reason.ASSISTANCE_UNRESOLVED,)
        and demand.reason not in (None, Reason.ASSISTANCE_UNRESOLVED)
    ):
        # The real cause comes first (for example no load at all), as in the single-joint path.
        sol = dataclasses.replace(sol, diagnostics=(demand.reason, *sol.diagnostics))
    sol = evaluate_coupled(
        sol, geometries, list(case.candidates), hw, tol, R_nontarget, nontarget, unassigned
    )
    return dataclasses.replace(sol, source=source)


def _add_coupled_motion_checks(run: RunResult) -> None:
    """Give every pose of a multi-pose coupled sweep each actuator's stroke and speed checks,
    built once over the whole run (``core.sweep.coupled_motion_checks``), and recompute each
    pose's feasibility with them. A single pose has no motion and gets none.

    Any exception while building or attaching them never loses the run and never lets a pose read
    as feasible. The checks go on every pose or on none. Then each pose gets one ``motion_checks``
    check, UNASSESSED with INTERNAL_INCONSISTENCY, the log names the error, and
    ``post_processing["motion_checks"]`` records it, so the CLI exits 7.
    """
    if len(run.case.poses) < 2:
        return  # one pose has no motion: never a motion check, nor a failed one
    solved = [p for p in run.poses if p.coupled is not None]
    try:
        extra = coupled_motion_checks(run)
        updated = [with_checks(p.coupled, extra) for p in solved]
    except Exception as exc:
        what = f"{type(exc).__name__}: {exc}"
        run.logs.append(f"coupled motion checks not made: {what}")
        run.post_processing[MOTION_CHECKS_STEP] = what
        fallback = Check(
            MOTION_CHECKS_STEP, Outcome.UNASSESSED, None, None, None, Reason.INTERNAL_INCONSISTENCY,
            f"stroke and speed could not be checked: {what}",
        )
        updated = [_with_fallback_check(p.coupled, fallback) for p in solved]
    for pose, sol in zip(solved, updated, strict=True):
        pose.coupled = sol


def _with_fallback_check(sol: CoupledSolution, check: Check) -> CoupledSolution:
    """``with_checks(sol, [check])``; if even that fails, the check is appended by hand and a
    feasible verdict drops to UNASSESSED (an infeasible one stays infeasible)."""
    try:
        return with_checks(sol, [check])
    except Exception:
        keep = sol.feasibility is Feasibility.INFEASIBLE
        return dataclasses.replace(
            sol, checks=(*sol.checks, check),
            feasibility=Feasibility.INFEASIBLE if keep else Feasibility.UNASSESSED,
        )


def coupled_reasons(sol: CoupledSolution) -> tuple[Reason, ...]:
    """The reasons behind a coupled feasibility: the checks' (fail reasons, then a failed
    cross-check's; else unassessed ones), then what makes the result approximate or unassessed.
    De-duplicated, first-seen order."""
    reasons: dict[Reason, None] = {}
    if sol.checks:
        for r in _check_reasons(sol.checks):
            reasons.setdefault(r)
    for r in sol.diagnostics:
        # A target row nobody reaches stays visible even when the result is exact (its demand
        # may simply be zero); the other diagnostics only explain a result that is not exact.
        if r is Reason.ZERO_LEVERAGE or (
            sol.status != STATUS_EXACT
            and (sol.status == SOLUTION_UNASSESSED or r is Reason.APPROXIMATE_ONLY)
        ):
            reasons.setdefault(r)
    return tuple(reasons)


def _log_candidate_errors(run: RunResult) -> None:
    n = sum(1 for p in run.poses for c in p.candidates if c.error is not None)
    if n:
        run.logs.append(f"{n} candidate evaluation(s) failed (see each candidate's error)")


def _row(
    case_id: str, input_hash: str, candidate_id: str, pose_id: str, output: str, value,
    unit: str, status: str, reason: str, source: Source,
) -> dict:
    """The one place a ``per_pose.csv`` row is built (column order is ``PER_POSE_COLUMNS``)."""
    return {
        "case_id": case_id,
        "candidate_id": candidate_id,
        "pose_id": pose_id,
        "output": output,
        "value": value,
        "unit": unit,
        "status": status,
        "reason": reason,
        "source": source.value,
        "input_sha256": input_hash,
    }


def _candidate_rows(run: RunResult, input_hash: str, pose: PoseResult) -> list[dict]:
    """Rows for one pose's candidates.

    ``source`` is never the run's: a computed load with a synthetic mount is a synthetic_fixture
    result. Geometry rows (length, transmission) and the residual row carry the mount's source.
    The required-force row's status is the candidate's feasibility, which was judged against the
    hardware ratings, so its source is ``feasibility_source``: the weaker of mount and hardware
    (synthetic hardware gives synthetic_fixture even for a computed mount). Its reason is the
    reasons behind the feasibility.
    """
    hw = run.case.hardware
    rows: list[dict] = []
    for cr in pose.candidates:
        if cr.geometry is not None:
            mount = cr.geometry.source
        else:  # no geometry (the candidate failed): cr.source is already the weaker of declared and backend
            mount = cr.source
            if mount is None:  # every producer sets it; a row must never carry an unlabelled mount
                raise AssertionError(
                    f"candidate {cr.candidate_id!r} at pose {pose.pose_id!r} has no geometry and no "
                    "source: cannot label its per_pose.csv rows"
                )

        def row(output, value, unit, status, reason, source=mount, cr=cr):
            return _row(run.case.case_id, input_hash, cr.candidate_id, pose.pose_id, output,
                        value, unit, status, reason, source)

        if cr.error is not None:
            rows.append(row("candidate", None, "", STATUS_FAILED, cr.error.value))
            continue
        sol, geo = cr.solution, cr.geometry
        if sol is not None:  # a coupled candidate has none: its force and residuals are the set's
            target = sol.coordinate
            # A null force always has reasons (an unknown demand or zero leverage), so the
            # status/reason rule for unknowns holds without a fallback here.
            rows.append(
                row(f"required_force:{target}", sol.force_N, "N", cr.feasibility.value,
                    ", ".join(r.value for r in cr.reasons), feasibility_source(mount, hw))
            )
            # The status follows the residual check: pass is ``ok``, fail and unassessed keep the
            # check's own words (as the reference_regression row does), and a failed check carries
            # its reason. A null residual means an unknown demand; the check's reason is then the
            # solver's (or the demand's).
            residual = next(c for c in cr.checks if c.name == f"residual:{target}")
            rows.append(
                row(f"residual_torque:{target}", sol.residual_Nm, TORQUE_UNIT,
                    STATUS_OK if residual.outcome is Outcome.PASS else residual.outcome.value,
                    residual.reason.value if residual.reason is not None else "")
            )
        rows.append(row("actuator_length", geo.length_m, "m", STATUS_OK, ""))
        for coord, r in zip(geo.coordinate_order, geo.transmission_m_per_rad, strict=True):
            rows.append(row(f"transmission:{coord}", r, "m/rad", STATUS_OK, ""))
    return rows


COUPLED_ROW_PREFIX = "coupled_"


def _coupled_rows(run: RunResult, input_hash: str, pose: PoseResult) -> list[dict]:
    """``per_pose.csv`` rows for a pose's coupled solution; none without one.

    Per actuator (its own ``candidate_id``): ``coupled_force``, whose status is the coupled
    feasibility and whose reason the reasons behind it. Per joint (``candidate_id`` empty):
    ``coupled_residual_torque:<coord>`` (every residual, the approximate ones included),
    ``coupled_support_torque:<coord>`` for every non-target coordinate and
    ``coupled_unassigned_demand:<coord>``. All carry the coupled source (the weakest of the
    mounts and the hardware). An unknown value is null with ``unassessed`` and the diagnostic.
    """
    sol = pose.coupled
    if sol is None:
        return []
    cause = (sol.diagnostics[0] if sol.diagnostics else Reason.NOT_MODELLED).value
    source = sol.source or run.source
    reasons = ", ".join(r.value for r in coupled_reasons(sol))

    def row(candidate_id, output, value, unit, status, reason):
        return _row(run.case.case_id, input_hash, candidate_id, pose.pose_id, output, value, unit,
                    status, reason, source)

    def known(value):  # status and reason of a value that is only known when the solve ran
        return (STATUS_OK, "") if value is not None else (STATUS_UNASSESSED, cause)

    rows = [
        row(cid, f"{COUPLED_ROW_PREFIX}force", f, "N", sol.feasibility.value,
            reasons if (reasons or f is not None) else cause)
        for cid, f in zip(sol.actuator_ids, sol.forces_N, strict=True)
    ]
    checks = {c.name: c for c in sol.checks}
    for coord, value in zip(sol.coordinate_order, sol.residual_Nm, strict=True):
        check = checks.get(f"residual:{coord}")
        if check is None:
            status, reason = known(value)
        else:  # as the single-joint residual row: pass is ``ok``, else the check's own words
            status = STATUS_OK if check.outcome is Outcome.PASS else check.outcome.value
            reason = check.reason.value if check.reason is not None else ""
        rows.append(row("", f"{COUPLED_ROW_PREFIX}residual_torque:{coord}", value, TORQUE_UNIT,
                        status, reason))
    for coord, value in sol.support_torque_Nm.items():
        rows.append(row("", f"{COUPLED_ROW_PREFIX}support_torque:{coord}", value, TORQUE_UNIT,
                        *known(value)))
    for coord, value in sol.unassigned_demand_Nm.items():
        rows.append(row("", f"{COUPLED_ROW_PREFIX}unassigned_demand:{coord}", value, TORQUE_UNIT,
                        *known(value)))
    return rows


# ------------------------------------------------------------------ CSV rows


def per_pose_rows(run: RunResult, input_hash: str) -> list[dict]:
    """One row per output for ``per_pose.csv``: ``write_bundle`` writes them as given.

    Load rows have ``candidate_id`` empty; each candidate adds rows with its id (required force,
    residual torque, actuator length, transmission), labelled with the mount's source (the
    required-force row with the weaker of mount and hardware, see ``_candidate_rows``). A failed
    pose gets a single ``pose`` row with a null value, status ``failed`` and its reason. An
    unknown value is null with status ``unassessed`` and a reason (never 0). A pose with a reference check also gets one
    ``reference_regression`` row (max abs difference) so a mismatch is visible in the CSV. The
    difference is computed by this run, so the row carries the run's source; the report's
    ``reference_comparison`` block keeps ``source: "reference"`` for the reference record.
    """
    def row(pose_id, output, value, unit, status, reason):
        return _row(run.case.case_id, input_hash, "", pose_id, output, value, unit, status,
                    reason, run.source)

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
        rows.extend(_coupled_rows(run, input_hash, pose))
    return rows
