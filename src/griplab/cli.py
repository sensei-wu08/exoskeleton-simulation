"""The ``griplab`` command line: smoke, audit, validate, doctor and run.

Exit codes: 0 ok (infeasible candidates included), 1 execution failed, 2 invalid input
(OUTPUT_EXISTS included), 3 model hash mismatch, 4 OpenSim version mismatch, 5 completed but
partial (at least one pose failed), 6 completed but a preserved-reference check failed
(reference mismatch; outranks 5), 7 completed but the summaries, the candidate comparison or a
coupled sweep's motion checks were not made (post-processing errors; the head line reads
``COMPLETED WITH POST-PROCESSING ERRORS``).
Precedence: 1 > 6 > 5 > 7 > 0. A failed candidate or an infeasible result keeps exit code 0.

Head line, first match wins: ``FAILED``, ``REFERENCE MISMATCH``, ``PARTIAL``, ``COMPLETED WITH
CANDIDATE ERRORS``, ``COMPLETED WITH POST-PROCESSING ERRORS``, ``COMPLETED, NO FEASIBLE CANDIDATE``,
``OK``. The no-feasible head (exit code stays 0, infeasible is a valid answer) needs candidates and
none feasible: a single-pose run judges each candidate's own result, a multi-pose run its summary
(feasible across the motion), and a coupled run the set's result at every pose (the set counts as
feasible only if every pose is; the head then says ``coupled set infeasible at k pose(s),
unassessed at j``). ``not_applicable`` counts as neither feasible nor infeasible, but is never
feasible: the head comes from the same function as report.json's ``feasible_candidates``, so ``OK``
means at least one candidate is feasible, or the case has no candidates. A non-zero count of unknown
outputs follows the counts (``, n output(s) unknown``).

``opensim`` and the OpenSim-touching modules (``griplab.osim.backend``, ``model``, ``audit``,
``component``) are imported lazily, only in the branches that need OpenSim, so
``run --backend analytic`` never imports them. It does import ``griplab.osim.environment``, which has
no top-level ``opensim`` import, for the one shared ``environment_identity``.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import uuid
from datetime import datetime, timezone
from pathlib import Path
from typing import TYPE_CHECKING

from griplab import doctor
from griplab.core.hashing import normalise_sha256
from griplab.core.states import Execution, Feasibility, GripLabError, Outcome, Reason, Source

if TYPE_CHECKING:
    from griplab.core import multijoint
    from griplab.core.analytic import PlanarFinger
    from griplab.core.case import Case, load_case
    from griplab.core.sweep import CandidateSummary, series_rows, weakest_source
    from griplab.pipeline import (
        COUPLED_ROW_PREFIX,
        DASH,
        STATUS_FAILED,
        STATUS_UNASSESSED,
        coupled_reasons,
        hardware_is_synthetic,
        per_pose_rows,
        resolve_reference,
        run_pipeline,
    )
    from griplab.reference import refuse_protected_output
    from griplab.report import (
        build_report,
        candidate_feasibility,
        coupled_pose_feasibilities,
        feasible_candidates,
        input_sha256,
        to_jsonable,
        write_bundle,
    )
    from griplab.results import POST_PROCESSING_STEPS

_RUNTIME_LOADED = False
_LAZY_NAMES = frozenset(
    {
        "multijoint", "PlanarFinger", "Case", "load_case", "CandidateSummary", "series_rows",
        "weakest_source", "COUPLED_ROW_PREFIX", "DASH", "STATUS_FAILED", "STATUS_UNASSESSED",
        "coupled_reasons", "hardware_is_synthetic", "per_pose_rows", "resolve_reference",
        "run_pipeline", "refuse_protected_output", "build_report", "candidate_feasibility",
        "coupled_pose_feasibilities", "feasible_candidates", "input_sha256", "to_jsonable",
        "write_bundle", "POST_PROCESSING_STEPS",
    }
)


def _load_runtime() -> None:
    """Import numerical/pipeline modules on first use so ``griplab doctor`` runs without numpy/scipy."""
    global _RUNTIME_LOADED
    if _RUNTIME_LOADED:
        return
    from griplab import pipeline, reference, report, results
    from griplab.core import analytic, case, multijoint, sweep

    exports = {
        "multijoint": multijoint,
        "PlanarFinger": analytic.PlanarFinger,
        "Case": case.Case,
        "load_case": case.load_case,
        "CandidateSummary": sweep.CandidateSummary,
        "series_rows": sweep.series_rows,
        "weakest_source": sweep.weakest_source,
        "COUPLED_ROW_PREFIX": pipeline.COUPLED_ROW_PREFIX,
        "DASH": pipeline.DASH,
        "STATUS_FAILED": pipeline.STATUS_FAILED,
        "STATUS_UNASSESSED": pipeline.STATUS_UNASSESSED,
        "coupled_reasons": pipeline.coupled_reasons,
        "hardware_is_synthetic": pipeline.hardware_is_synthetic,
        "per_pose_rows": pipeline.per_pose_rows,
        "resolve_reference": pipeline.resolve_reference,
        "run_pipeline": pipeline.run_pipeline,
        "refuse_protected_output": reference.refuse_protected_output,
        "build_report": report.build_report,
        "candidate_feasibility": report.candidate_feasibility,
        "coupled_pose_feasibilities": report.coupled_pose_feasibilities,
        "feasible_candidates": report.feasible_candidates,
        "input_sha256": report.input_sha256,
        "to_jsonable": report.to_jsonable,
        "write_bundle": report.write_bundle,
        "POST_PROCESSING_STEPS": results.POST_PROCESSING_STEPS,
    }
    ns = globals()
    for name, value in exports.items():
        ns.setdefault(name, value)
    _RUNTIME_LOADED = True


def __getattr__(name: str):
    if name in _LAZY_NAMES:
        _load_runtime()
        return globals()[name]
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")

EXIT_OK, EXIT_FAILED, EXIT_INPUT, EXIT_HASH, EXIT_VERSION, EXIT_PARTIAL = 0, 1, 2, 3, 4, 5
# A completed run whose preserved-reference check failed: the numbers are wrong, so this
# outranks EXIT_PARTIAL (missing poses). The bundle is still written, with the mismatch recorded.
EXIT_REFERENCE_MISMATCH = 6
# A completed run whose summaries or candidate comparison were not made (Michael, 2026-11-26),
# or whose coupled-sweep motion checks were not made.
# The poses and the bundle are written; the missing step is in report.json `post_processing`.
# Below EXIT_PARTIAL: missing poses outrank a missing summary.
EXIT_POST_PROCESSING = 7

_INPUT_ERRORS = frozenset(
    {
        Reason.INVALID_INPUT,
        Reason.MISSING_FIELD,
        Reason.NON_FINITE,
        Reason.UNIT_UNKNOWN,
        Reason.FRAME_UNSUPPORTED,
        Reason.MODEL_NOT_FOUND,
        Reason.MODEL_PARSE_ERROR,
        Reason.BODY_NOT_FOUND,
        Reason.COORDINATE_NOT_FOUND,
        Reason.DEPENDENT_COORDINATE,
        Reason.OUTPUT_EXISTS,
        Reason.UNSUPPORTED_SCOPE,
        Reason.SAME_BODY,
    }
)


def exit_code_for(reason: Reason) -> int:
    """Process exit code for a GripLabError reason."""
    if reason is Reason.MODEL_HASH_MISMATCH:
        return EXIT_HASH
    if reason is Reason.OPENSIM_VERSION_MISMATCH:
        return EXIT_VERSION
    if reason in _INPUT_ERRORS:
        return EXIT_INPUT
    return EXIT_FAILED


def _print_error(exc: GripLabError) -> None:
    suffix = "" if exc.field is None else f" (field: {exc.field})"
    print(f"error: {exc.reason.value}: {exc.message}{suffix}", file=sys.stderr)


def make_run_id() -> str:
    """``<UTC yyyymmddTHHMMSSZ>-<8 hex of uuid4>``. Module-level so tests can replace it."""
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    return f"{stamp}-{uuid.uuid4().hex[:8]}"


def _utc_now() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


# ------------------------------------------------------------------ helpers


def _model_file(raw: str | Path) -> Path:
    path = Path(raw)
    if path.suffix.lower() != ".osim":
        raise GripLabError(Reason.INVALID_INPUT, f"model file must end in .osim: {path}", "model")
    path = path.resolve()
    if not path.is_file():
        raise GripLabError(Reason.MODEL_NOT_FOUND, f"model file not found: {path}", "model")
    return path


def resolve_model_path(case: Case, flag: str | None) -> Path:
    """Model path order: ``--model`` flag, then the case's ``model.path``, then GRIPLAB_MODEL."""
    for candidate in (flag, case.model.path, os.environ.get("GRIPLAB_MODEL")):
        if candidate:
            return _model_file(candidate)
    raise GripLabError(
        Reason.MODEL_NOT_FOUND,
        "no model given: use --model, the case's model.path or the GRIPLAB_MODEL variable",
        "model",
    )


def _write_json(path: Path, data: dict) -> Path:
    """Write `data` as JSON. The caller has already run ``refuse_protected_output`` on `path`."""
    _load_runtime()
    path = Path(path).resolve()
    text = json.dumps(to_jsonable(data), ensure_ascii=False, allow_nan=False, indent=2) + "\n"
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")
    except OSError as exc:
        raise GripLabError(Reason.INVALID_INPUT, f"cannot write {path}: {exc}", "out") from None
    return path


# ------------------------------------------------------------------ smoke and audit


def _cmd_smoke(args: argparse.Namespace) -> int:
    _load_runtime()
    model = _model_file(args.model)
    if args.json_out:  # before any OpenSim work: nothing is written on a refusal
        refuse_protected_output(Path(args.json_out), model, "json-out")
    from griplab.osim.backend import OpenSimBackend
    from griplab.osim.model import load_model

    lm = load_model(model, args.expected_sha256, args.allow_hash_mismatch)
    backend = OpenSimBackend(lm)
    info = {
        "backend": "opensim",
        "path": str(lm.path.resolve()),
        "model_name": str(lm.model.getName()),
        "sha256": lm.sha256,
        "expected_sha256": lm.expected_sha256,
        "hash_status": lm.hash_status,
        "opensim_version": lm.opensim_version,
        "warnings": list(lm.warnings),
        "n_bodies": len(backend.body_names()),
        "n_coordinates": int(lm.model.getCoordinateSet().getSize()),
        "n_independent_coordinates": len(backend.independent_coordinates()),
        "independent_coordinates": list(backend.independent_coordinates()),
    }
    if args.json_out:
        _write_json(Path(args.json_out), info)
    print(json.dumps(to_jsonable(info), ensure_ascii=False, allow_nan=False, indent=2))
    return EXIT_OK


def _cmd_audit(args: argparse.Namespace) -> int:
    _load_runtime()
    model = _model_file(args.model)
    # before anything is loaded: never risk the source model file
    refuse_protected_output(Path(args.out), model, "out")
    out = Path(args.out).resolve()
    from griplab.osim.audit import audit_model
    from griplab.osim.model import load_model

    lm = load_model(model, None)
    written = _write_json(out, audit_model(lm))
    print(f"audit written: {written}")
    return EXIT_OK


# ------------------------------------------------------------------ validate


_VALIDATE_SCOPE_NOTE = (
    "model body/coordinate names and physics limits are not checked without a model"
)


def _print_json(data: dict) -> None:
    print(json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2))


def _cmd_validate(args: argparse.Namespace) -> int:
    """Parse the case (``load_case`` expands ``pose_range``). No model is loaded, nothing written."""
    _load_runtime()
    try:
        case = load_case(Path(args.case).resolve())
    except GripLabError as exc:
        if not args.json:
            raise  # main() prints the standard error line
        _print_json(
            {"valid": False, "reason": exc.reason.value, "message": exc.message, "field": exc.field}
        )
        return exit_code_for(exc.reason)
    summary = {
        "valid": True,
        "case_id": case.case_id,
        "schema_version": case.schema,
        "solver": case.scope.solver,
        "n_poses": len(case.poses),
        "n_candidates": len(case.candidates),
        "has_load": case.load is not None,
        "has_pose_range": case.pose_range is not None,
        "scope_note": _VALIDATE_SCOPE_NOTE,
    }
    if args.json:
        _print_json(summary)
    else:
        print(
            f"VALID: {case.case_id} ({case.scope.solver}, {len(case.poses)} pose(s), "
            f"{len(case.candidates)} candidate(s))"
        )
        print(f"note: {_VALIDATE_SCOPE_NOTE}")
    return EXIT_OK


# ------------------------------------------------------------------ doctor


def _cmd_doctor(args: argparse.Namespace) -> int:
    model = (os.environ.get("GRIPLAB_MODEL") or None) if args.model is None else args.model
    report = doctor.diagnose(model, args.expected_sha256, with_opensim=not args.no_opensim)
    if args.json:
        checks = [vars(check) for check in report.checks]
        _print_json({"ok": report.ok, "checks": checks, "scope_note": doctor.SCOPE_NOTE})
    else:
        for check in report.checks:
            print(f"[{check.status}] {check.name}: {check.detail}")
        print(f"note: {doctor.SCOPE_NOTE}")
        print("no check failed" if report.ok else "FAILED: see the [fail] lines")
    if report.invalid_input:
        return EXIT_INPUT
    if report.hash_mismatch:
        return EXIT_HASH
    return EXIT_OK if report.ok else EXIT_FAILED


# ------------------------------------------------------------------ run


def _mismatched_checks(run) -> list:
    """Reference checks that failed; the single rule behind the summary line and exit code 6."""
    return [
        p.reference_check
        for p in run.poses
        if p.reference_check is not None and p.reference_check.outcome is Outcome.FAIL
    ]


def _format_value(value: float) -> str:
    return f"{value:.6g}"


def _source_label(run) -> str:
    """The bracketed source note for the head line, or "" when everything is computed.

    A computed run whose candidates use a synthetic mount, or were judged against synthetic
    hardware, is not 'computed' end to end, so the mount's source and the hardware's source are
    named (hard rule 2). A run that is not computed is labelled with its own source only.
    """
    _load_runtime()
    if run.source is not Source.COMPUTED:
        return f" [{run.source.value}]"
    parts = []
    mounts = sorted(
        {
            c.geometry.source.value
            for p in run.poses
            for c in p.candidates
            if c.geometry is not None and c.geometry.source is not Source.COMPUTED
        }
    )
    if mounts:
        parts.append(f"mount {', '.join(mounts)}")
    hw = run.case.hardware
    judged = any(c.solution is not None for p in run.poses for c in p.candidates) or any(
        p.coupled is not None for p in run.poses
    )
    if hardware_is_synthetic(hw) and judged:
        parts.append(f"hardware {hw.source}")
    return f" [{', '.join(parts)}]" if parts else ""


def _candidate_line(pose_id: str, cr) -> str:
    """``<pose> <candidate> <coordinate>: <force> N (<push|pull>) — <verdict>``.

    The verdict carries the feasibility, its reasons and the sources.
    """
    if cr.error is not None:
        return f"{pose_id} {cr.candidate_id}: failed ({cr.error.value}): {cr.message}"
    sol = cr.solution
    if sol.force_N is None:
        shown = f"unknown ({sol.reason.value})"  # a null force always carries the solver's reason
    else:
        shown = f"{_format_value(sol.force_N)} N ({sol.direction})"
    return f"{pose_id} {cr.candidate_id} {sol.coordinate}: {shown} — {cr.verdict}"


def _coupled_line(pose_id: str, s) -> str:
    """``coupled <pose>: <status> (<objective>) forces <id> <force> N, ...; max |residual| ...;
    feasibility <f> [reasons] [<source>]``.

    An unassessed result names why and shows no number (unknown is never printed as 0). An
    approximate one lists every joint's residual. Diagnostics (over actuated, non unique, ...)
    and the largest support torque are shown when there are any. The source is always named.
    """
    _load_runtime()
    source = "no source" if s.source is None else s.source.value
    reasons = coupled_reasons(s)
    feasibility = f"feasibility {s.feasibility.value}"
    if reasons:
        feasibility += f" [{', '.join(r.value for r in reasons)}]"
    if s.status == multijoint.STATUS_UNASSESSED:
        why = ", ".join(r.value for r in s.diagnostics)
        note = f": {s.message}" if s.message else ""
        return f"coupled {pose_id}: unassessed ({why}), forces unknown{note}; {feasibility} [{source}]"
    forces = ", ".join(
        f"{cid} {f:+.6g} N" for cid, f in zip(s.actuator_ids, s.forces_N, strict=True)
    )
    residuals = [abs(r) for r in s.residual_Nm]
    parts = [f"coupled {pose_id}: {s.status} ({s.objective}) forces {forces}"]
    if s.status == multijoint.STATUS_APPROXIMATE:
        every = ", ".join(
            f"{c} {_format_value(r)} N·m" for c, r in zip(s.coordinate_order, s.residual_Nm, strict=True)
        )
        parts.append(f"residuals {every} (max |residual| {_format_value(max(residuals))} N·m)")
    else:
        parts.append(f"max |residual| {_format_value(max(residuals))} N·m")
    known = {c: t for c, t in s.support_torque_Nm.items() if t is not None}
    if known:
        worst = max(known, key=lambda c: abs(known[c]))
        parts.append(f"max |support torque| {_format_value(abs(known[worst]))} N·m on {worst}")
    if s.diagnostics:
        parts.append("diagnostics " + ", ".join(r.value for r in s.diagnostics))
    parts.append(feasibility)
    return "; ".join(parts) + f" [{source}]"


def _summary_line(s: CandidateSummary) -> str:
    """``summary <candidate>: ...`` for a multi-pose run. Unknowns are named, never shown as 0,
    and the source label and the discrete-samples note are always there (hard rule 2)."""
    _load_runtime()

    def n(value, unit, none):
        return none if value is None else f"{_format_value(value)} {unit}"

    # With no solved force the maxima are unknown, not "no push": nothing says the force is zero.
    push = n(s.max_push_N, "N", "unknown" if s.n_solved == 0 else "no push")
    pull = n(s.max_pull_N, "N", "unknown" if s.n_solved == 0 else "no pull")
    stroke = "stroke " + n(s.stroke_m, "m", "unknown")
    if s.max_length_rate_m_per_s is None:
        speed = f"speed not available ({s.speed_reason.value})"
    else:
        speed = f"max length rate {_format_value(s.max_length_rate_m_per_s)} m/s"
    flips = "no force direction change"
    if s.direction_changes:
        flips = f"force direction changes at {', '.join(s.direction_changes)}"
    # n_failed counts candidate errors as well as failed poses, so it is stated per candidate.
    failed = f", {s.n_failed} failed for this candidate" if s.n_failed else ""
    source = "no source" if s.source is None else s.source.value
    return (
        f"summary {s.candidate_id}: {s.n_poses} poses{failed}; max push {push}, max pull {pull}; "
        f"{stroke}; {flips}; {speed} {DASH} {s.feasibility.value} [{source}] ({s.sampling_note})"
    )


def _comparison_line(run) -> str:
    """``comparison: best among tested candidates: <ranked ids or none> [<weakest source>]``.

    Candidates left out of the ranking are counted, never hidden, and the weakest source label
    of the candidates is always shown (hard rule 2)."""
    _load_runtime()
    c = run.comparison
    left_out = len(c.unassessed) + len(c.ineligible)
    note = f" ({len(c.unassessed)} unassessed, {len(c.ineligible)} infeasible, not ranked)" if left_out else ""
    source = weakest_source(s.source for s in run.summaries)
    shown = "no source" if source is None else source.value
    return f"comparison: {c.label}: {', '.join(c.ranked) or 'none'}{note} [{shown}]"


_HEAD_OK = "OK:"
_HEAD_CANDIDATE_ERRORS = "COMPLETED WITH CANDIDATE ERRORS:"
_HEAD_POST_PROCESSING_ERRORS = "COMPLETED WITH POST-PROCESSING ERRORS:"
_HEAD_NO_FEASIBLE = "COMPLETED, NO FEASIBLE CANDIDATE:"


def _no_feasible_detail(run) -> str | None:
    """The counts for the no-feasible head, or None when the head must not be this one.

    The decision comes from ``feasible_candidates`` (the same function that fills
    ``report.json``), so the head and the report cannot disagree: whenever candidates exist and
    none is feasible, ``OK:`` is never the head. An unknown answer (None) or a run without
    candidates returns None. The counts come from ``candidate_feasibility``: a single-pose run's
    own results, a multi-pose run's summaries; a ``not_applicable`` candidate is counted apart,
    as neither feasible nor infeasible. For a coupled run they are the set's result at each pose
    (the set is feasible only if every pose is): ``unassessed`` there is every pose that is
    neither feasible nor infeasible, a missing or not applicable result included.
    """
    _load_runtime()
    feasible, _ = feasible_candidates(run)
    if feasible is None or feasible or not run.case.candidates:
        return None
    if run.case.scope.solver == "coupled":
        poses = coupled_pose_feasibilities(run)
        infeasible = poses.count(Feasibility.INFEASIBLE)
        unassessed = len(run.case.poses) - infeasible - poses.count(Feasibility.FEASIBLE)
        return f"coupled set infeasible at {infeasible} pose(s), unassessed at {unassessed}"
    by_id, _ = candidate_feasibility(run)
    values = list(by_id.values())
    detail = f"{values.count(Feasibility.INFEASIBLE)} infeasible, {values.count(Feasibility.UNASSESSED)} unassessed"
    not_applicable = values.count(Feasibility.NOT_APPLICABLE)
    return detail + (f", {not_applicable} not applicable" if not_applicable else "")


def _post_processing_failures(run) -> list[str]:
    """The post-processing steps that were not made, in a fixed order (summaries, comparison, and
    a coupled sweep's motion checks)."""
    _load_runtime()
    return [step for step in POST_PROCESSING_STEPS if step in run.post_processing]


def _summary_lines(run, rows: list[dict]) -> list[str]:
    _load_runtime()
    n, total = run.n_failed_poses, len(run.case.poses)
    # A candidate that failed (exit code 0) must never leave the head reading as a clean OK.
    cand_failed = sum(1 for p in run.poses for c in p.candidates if c.error is not None)
    failed_note = f", {cand_failed} candidate(s) failed" if cand_failed else ""
    post_failed = _post_processing_failures(run)
    unknown = 0
    post_note = ", " + ", ".join(f"{step} not made" for step in post_failed) if post_failed else ""
    if run.execution is Execution.FAILED:
        head = f"FAILED: run did not complete ({n} of {total} poses failed){failed_note}"
    elif run.partial:
        head = f"PARTIAL: {n} of {total} poses failed{failed_note}"
    else:
        # Unknown outputs: unassessed or infeasible-without-a-value rows, and a failed
        # candidate's row (its value is unknown too). A failed pose's row is counted by n above.
        unknown = sum(
            1
            for r in rows
            if r["value"] is None
            and (r["status"] in (STATUS_UNASSESSED, Feasibility.INFEASIBLE.value)
                 or (r["status"] == STATUS_FAILED and r["candidate_id"]))
        )
        label = _source_label(run)
        # A completed run with failed candidates (exit 0), or with summaries, a comparison or a
        # coupled sweep's motion checks that were not made (exit 7), is never headed "OK:".
        # Candidate errors outrank the other here.
        if cand_failed:
            ok, tail = _HEAD_CANDIDATE_ERRORS, failed_note
        elif post_failed:
            ok, tail = _HEAD_POST_PROCESSING_ERRORS, post_note
        else:
            ok, tail = _HEAD_OK, ""
        if unknown:
            head = f"{ok} {total} pose(s) run, {unknown} output(s) unknown{tail}{label}"
        elif tail:  # a failed candidate row always counts as unknown, so only post-processing gets here
            head = f"{ok} {total} pose(s) run{tail}{label}"
        elif run.source is Source.COMPUTED and not label:
            head = f"{ok} {total} pose(s) computed"
        else:
            head = f"{ok} {total} pose(s) run{label}"
    mismatched = _mismatched_checks(run)
    # Lowest precedence below the errors: a clean run where no candidate is feasible. Exit code 0.
    no_feasible = _no_feasible_detail(run) if head.startswith(_HEAD_OK) and not mismatched else None
    if no_feasible is not None:
        unknown_note = f", {unknown} output(s) unknown" if unknown else ""
        head = f"{_HEAD_NO_FEASIBLE} {total} pose(s) run, {no_feasible}{unknown_note}{_source_label(run)}"
    # Precedence: FAILED, reference mismatch, PARTIAL, candidate errors, post-processing errors,
    # no feasible candidate, OK. The comparison line already shows "none" under a higher head.
    for completed_head in (_HEAD_OK, _HEAD_CANDIDATE_ERRORS, _HEAD_POST_PROCESSING_ERRORS):
        if mismatched and head.startswith(completed_head):
            head = "COMPLETED WITH REFERENCE MISMATCH:" + head[len(completed_head):]
            break
    if run.reference_uncompared is not None:
        # A declared reference that no pose was checked against must not read as a clean pass.
        head += " (reference declared but not compared)"
    lines = [head]
    if post_failed and not head.startswith(_HEAD_POST_PROCESSING_ERRORS):
        # A higher-precedence head took the first line: the failure still gets its own line.
        lines.append(
            "POST-PROCESSING ERRORS: "
            + "; ".join(f"{step} not made: {run.post_processing[step]}" for step in post_failed)
        )
    if mismatched:
        tolerance = next((c.threshold for c in mismatched if c.threshold is not None), None)
        shown = "unknown" if tolerance is None else f"{_format_value(tolerance)} N·m"
        lines.insert(
            0,
            f"REFERENCE MISMATCH: {len(mismatched)} pose(s) differ from the preserved reference "
            f"(tolerance {shown})",
        )
    messages = {p.pose_id: p.message for p in run.poses if p.error is not None}
    for r in rows:
        if r["candidate_id"] or r["output"].startswith(COUPLED_ROW_PREFIX):
            continue  # candidates and the coupled set get their own lines below
        if r["status"] == "failed":
            shown = f"failed ({r['reason']})"
            if messages.get(r["pose_id"]):
                shown += f": {messages[r['pose_id']]}"
        elif r["value"] is None:
            shown = f"unknown ({r['reason']})"
        else:
            shown = f"{_format_value(r['value'])} {r['unit']}"
        lines.append(f"{r['pose_id']}  {r['output']}: {shown} [{r['status']}]")
    for pose in run.poses:
        # A coupled candidate has no solution of its own: only an error is worth a line.
        lines.extend(
            _candidate_line(pose.pose_id, cr)
            for cr in pose.candidates
            if cr.error is not None or cr.solution is not None
        )
        if pose.coupled is not None:
            lines.append(_coupled_line(pose.pose_id, pose.coupled))
    lines.extend(f"warning: {w.reason.value}: {w.message}" for w in run.coupled_warnings)
    lines.extend(_summary_line(s) for s in run.summaries if s.n_poses > 1)
    if run.comparison is not None:
        lines.append(_comparison_line(run))
    lines.extend(f"note: {line}" for line in run.logs)
    return lines


def _check_output_target(out_root: Path, run_id: str) -> None:
    """Fail early (before the pipeline runs) when the result or its temp dir already exists."""
    for name in (run_id, f".tmp-{run_id}"):
        if os.path.lexists(out_root / name):
            raise GripLabError(
                Reason.OUTPUT_EXISTS, f"result directory already exists: {out_root / name}"
            )


def _cmd_run(args: argparse.Namespace) -> int:
    _load_runtime()
    refuse_protected_output(Path(args.out), None, "out")  # before anything is read or written
    out_root = Path(args.out).resolve()
    if os.path.lexists(out_root) and not out_root.is_dir():
        raise GripLabError(Reason.INVALID_INPUT, f"--out is not a directory: {out_root}", "out")
    case = load_case(Path(args.case).resolve())
    reference = resolve_reference(case)
    run_id = make_run_id()
    _check_output_target(out_root, run_id)
    # Made only after the case loads, so a bad case file leaves no empty folder; an --out that
    # cannot be made (a path under a file, no permission) stops here, before any pose runs. The
    # folders this run makes are removed again if it stops before the bundle is written.
    made = _missing_folders(out_root)
    try:
        return _run_into(args, case, reference, run_id, out_root)
    except BaseException:  # once a bundle is in the folder, rmdir leaves it alone
        _remove_empty_folders(made)
        raise


def _missing_folders(path: Path) -> list[Path]:
    """The folders from ``path`` up to (not including) its first existing ancestor, deepest
    first: what ``mkdir(parents=True)`` would make."""
    missing = []
    while not os.path.lexists(path):
        missing.append(path)
        if path.parent == path:
            break
        path = path.parent
    return missing


def _remove_empty_folders(folders: list[Path]) -> None:
    """Remove the given folders, deepest first, each only if empty (``rmdir``, never a recursive
    delete). A folder that was never made (``mkdir`` made its parent, then failed) is skipped;
    any other failure stops the loop, since the parents of a folder that is not empty are not
    empty either. Never raises, so the error that stopped the run is the one reported."""
    for folder in folders:
        if not os.path.lexists(folder):  # False too for a name the OS refuses or cannot name
            continue
        try:
            folder.rmdir()
        except OSError:
            return


def _run_into(args, case, reference, run_id: str, out_root: Path) -> int:
    """Make ``--out``, run the case and write the bundle into it; returns the exit code."""
    _load_runtime()
    try:
        out_root.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        raise GripLabError(
            Reason.INVALID_INPUT, f"cannot create --out {out_root}: {exc}", "out"
        ) from None
    ignored_model = args.backend == "analytic" and bool(args.model or case.model.path)
    from griplab.osim.environment import environment_identity  # pure: it never imports opensim

    if args.backend == "analytic":
        backend = PlanarFinger()
        model_identity = {"backend": "analytic", "sha256": None}
        environment = environment_identity(with_opensim=False)
    else:
        from griplab.osim.backend import OpenSimBackend
        from griplab.osim.model import load_model

        model_path = resolve_model_path(case, args.model)
        lm = load_model(model_path, case.model.sha256, case.model.allow_hash_mismatch)
        backend = OpenSimBackend(lm)
        model_identity = {
            "backend": "opensim",
            "path": str(lm.path.resolve()),
            "sha256": lm.sha256,
            "expected_sha256": lm.expected_sha256,
            "hash_status": lm.hash_status,
            "opensim_version": lm.opensim_version,
            "warnings": list(lm.warnings),
            "reference_model_sha256": normalise_sha256(case.model.reference_sha256),
        }
        environment = environment_identity()

    started = _utc_now()
    run = run_pipeline(case, backend, reference)
    finished = _utc_now()
    if ignored_model:
        run.logs.append("the analytic backend uses no model, so the given model is ignored")

    has_check = any(p.reference_check is not None for p in run.poses)
    report = build_report(
        run,
        run_id=run_id,
        started_utc=started,
        finished_utc=finished,
        model_identity=model_identity,
        environment=environment,
        reference=reference if has_check else None,
    )
    rows = per_pose_rows(run, input_sha256(case.raw))
    bundle = write_bundle(report, out_root, rows, series_rows(run))

    for line in _summary_lines(run, rows):
        print(line)
    print(f"bundle: {bundle}")
    if run.execution is not Execution.COMPLETED:
        return EXIT_FAILED
    if _mismatched_checks(run):
        return EXIT_REFERENCE_MISMATCH
    if run.partial:
        return EXIT_PARTIAL
    if _post_processing_failures(run):
        return EXIT_POST_PROCESSING
    return EXIT_OK


# ------------------------------------------------------------------ entry point


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="griplab",
        description="Static finger-actuator calculator. Not a validated simulation.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    smoke = sub.add_parser("smoke", help="load a model, initialise it, print identity and counts")
    smoke.add_argument("model")
    smoke.add_argument("--expected-sha256", default=None, metavar="HEX")
    smoke.add_argument("--allow-hash-mismatch", action="store_true")
    smoke.add_argument(
        "--json-out", default=None, metavar="PATH", help="(overwritten if it exists)"
    )
    smoke.set_defaults(func=_cmd_smoke)

    audit = sub.add_parser("audit", help="write a machine-readable audit of a model")
    audit.add_argument("model")
    audit.add_argument("--out", required=True, metavar="PATH", help="(overwritten if it exists)")
    audit.set_defaults(func=_cmd_audit)

    validate = sub.add_parser("validate", help="check a case file without a model; writes nothing")
    validate.add_argument("case")
    validate.add_argument("--json", action="store_true", help="print the result as JSON")
    validate.set_defaults(func=_cmd_validate)

    check = sub.add_parser("doctor", help="check the environment and model hash; writes nothing")
    check.add_argument("--model", default=None, metavar="PATH", help="(default: GRIPLAB_MODEL)")
    check.add_argument("--expected-sha256", default=None, metavar="HEX", help="(default: the pinned Wrist_Model)")
    check.add_argument("--json", action="store_true", help="print the result as JSON")
    check.add_argument("--no-opensim", action="store_true", help="do not import opensim")
    check.set_defaults(func=_cmd_doctor)

    run = sub.add_parser("run", help="run a case and write a result bundle")
    run.add_argument("case")
    run.add_argument("--out", required=True, metavar="DIR")
    run.add_argument("--model", default=None, metavar="PATH")
    run.add_argument("--backend", choices=("opensim", "analytic"), default="opensim")
    run.set_defaults(func=_cmd_run)
    return parser


def main(argv: list[str] | None = None) -> int:
    try:
        args = _build_parser().parse_args(argv)
    except SystemExit as exc:  # argparse: 0 for --help, 2 for a usage error
        return exc.code if isinstance(exc.code, int) else EXIT_INPUT
    try:
        return args.func(args)
    except GripLabError as exc:
        _print_error(exc)
        return exit_code_for(exc.reason)
    except KeyboardInterrupt:
        print(f"error: {Reason.CANCELLED.value}: interrupted", file=sys.stderr)
        return EXIT_FAILED
    except Exception as exc:  # noqa: BLE001 -- last resort: any crash becomes exit 1 with a message
        print(f"error: unexpected: {type(exc).__name__}: {exc}", file=sys.stderr)
        return EXIT_FAILED


def entry() -> int:
    """Console-script entry: make output UTF-8 (so ``N·m`` prints), then run ``main``.

    ``main`` itself never changes the global streams, so tests can call it freely.
    """
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.reconfigure(encoding="utf-8", errors="replace")
        except Exception:  # noqa: BLE001, S110 -- UTF-8 output is a nicety, never a reason to stop
            pass  # not a text stream that can be reconfigured
    return main()


if __name__ == "__main__":
    sys.exit(entry())
