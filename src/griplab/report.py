"""Provenance-complete reports and atomic result bundles (G0.7, G10.3, G10.5, G10.6).

Pure Python; never imports opensim or griplab.osim. The environment and model identity are
passed in by the caller. NaN/inf never reach the output, ``-0.0`` is written as ``0.0``, and
an unknown value stays ``None`` (``null`` in JSON, an empty cell in CSV).
"""

from __future__ import annotations

import csv
import dataclasses
import enum
import hashlib
import json
import math
import os
import shutil
from pathlib import Path
from typing import Any

import numpy as np

from griplab.core.feasibility import unmodelled_checks
from griplab.core.parsing import as_float
from griplab.core.states import Feasibility, GripLabError, Outcome, Reason, Source
from griplab.core.sweep import STATUS_OK, pose_set_record
from griplab.reference import ReferenceRecord
from griplab.results import MOTION_CHECKS_STEP, RunResult

# 0.2: ``unmodelled_checks`` now lists the six physical-review checks (0.1 held the scope
# exclusions, which moved to ``scope_exclusions``); ``reference_uncompared`` was added.
REPORT_SCHEMA = "griplab-report/0.2"

UNITS = {"angle": "rad", "length": "m", "force": "N", "torque": "N·m", "transmission": "m/rad"}

PER_POSE_COLUMNS = (
    "case_id", "candidate_id", "pose_id", "output", "value", "unit", "status", "reason", "source",
    "input_sha256",
)
_BUNDLE_FILES = ("report.json", "per_pose.csv", "series.csv")


# ------------------------------------------------------------------ JSON conversion


def _float(x: float) -> float:
    if not math.isfinite(x):
        raise ValueError(f"non-finite number {x!r} cannot be written to the output")
    return as_float(x)  # -0.0 -> 0.0


def to_jsonable(obj: Any) -> Any:
    """Convert dataclasses, enums, numpy values, tuples and containers to plain JSON types.

    NaN or inf anywhere raises ValueError; ``-0.0`` becomes ``0.0``; an unsupported type
    raises TypeError. The input is never mutated.
    """
    if obj is None or (isinstance(obj, str) and not isinstance(obj, enum.Enum)):
        return obj
    if isinstance(obj, enum.Enum):
        return to_jsonable(obj.value)
    if isinstance(obj, (bool, np.bool_)):
        return bool(obj)
    if isinstance(obj, (int, np.integer)):
        return int(obj)
    if isinstance(obj, (float, np.floating)):
        return _float(float(obj))
    if isinstance(obj, np.ndarray):
        return to_jsonable(obj.tolist())
    if dataclasses.is_dataclass(obj) and not isinstance(obj, type):
        return {f.name: to_jsonable(getattr(obj, f.name)) for f in dataclasses.fields(obj)}
    if isinstance(obj, dict):
        out = {}
        for key, value in obj.items():
            if isinstance(key, enum.Enum):
                key = key.value
            if not isinstance(key, str):
                raise TypeError(f"JSON object keys must be strings, got {type(key).__name__}")
            out[key] = to_jsonable(value)
        return out
    if isinstance(obj, (list, tuple)):
        return [to_jsonable(v) for v in obj]
    if isinstance(obj, Path):
        return str(obj)
    raise TypeError(f"cannot convert {type(obj).__name__} to JSON")


def _dumps(obj: Any, **kw) -> str:
    return json.dumps(to_jsonable(obj), ensure_ascii=False, allow_nan=False, **kw)


def input_sha256(raw: dict) -> str:
    """SHA-256 of the canonical JSON of the case's source dict.

    Canonical form: ``json.dumps(raw, sort_keys=True, separators=(",", ":"),
    ensure_ascii=False, allow_nan=False)`` in UTF-8.

    Deliberate normalisation: ``-0.0`` is turned into ``0.0`` first (the same rule the report
    applies to its snapshot). The hash therefore equals the plain formula above for every input
    that contains no ``-0.0``, and it can always be reproduced from the ``input_snapshot``
    stored in the report. NaN or inf raises ValueError.
    """
    text = json.dumps(
        to_jsonable(raw),
        sort_keys=True,
        separators=(",", ":"),
        ensure_ascii=False,
        allow_nan=False,
    )
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


# ------------------------------------------------------------------ report


def post_processing_record(run: RunResult) -> dict:
    """Did the summaries and the comparison (and a coupled sweep's motion checks) get made? A
    script can check this field.

    Each step is ``{"status": "ok" | "failed" | "not_applicable", "reason": str | None}``. For
    ``failed`` the reason is the failure's message (never empty). ``not_applicable`` means there
    is nothing to summarise or compare: either the case has no candidates (reason ``None``) or
    the run's kind says so (a coupled run solves its candidates together and never ranks them
    against each other; the reason says that). Otherwise the reason is ``None``. A single-pose
    run with a candidate still gets both (the CLI only prints the summary line for several poses).
    """
    record = {}
    for step in ("summaries", "comparison"):
        if step in run.post_processing:
            record[step] = {"status": "failed", "reason": run.post_processing[step] or "unknown failure"}
        elif step in run.post_processing_not_applicable:
            record[step] = {"status": "not_applicable", "reason": run.post_processing_not_applicable[step]}
        elif not run.case.candidates:
            record[step] = {"status": "not_applicable", "reason": None}
        else:
            record[step] = {"status": "ok", "reason": None}
    # A coupled sweep's motion checks are attached to the poses, not a separate output: the step
    # is listed only when it failed (the poses then carry an unassessed motion_checks check).
    if MOTION_CHECKS_STEP in run.post_processing:
        reason = run.post_processing[MOTION_CHECKS_STEP] or "unknown failure"
        record[MOTION_CHECKS_STEP] = {"status": "failed", "reason": reason}
    return record


def coupled_pose_feasibilities(run: RunResult) -> list[Feasibility]:
    """The coupled set's feasibility at each pose that has a coupled result, in run order."""
    return [p.coupled.feasibility for p in run.poses if p.coupled is not None]


def candidate_feasibility(run: RunResult) -> tuple[dict[str, Feasibility] | None, str | None]:
    """The feasibility that decides each candidate, by candidate id in case order, and why unknown.

    A coupled run solves its candidates as one set: the set is feasible only if its coupled
    result is feasible at every pose (so across the whole motion), and then every actuator is
    listed; otherwise no actuator is (the set is ``infeasible`` if any pose is, else
    ``unassessed``). A single-pose run uses the candidate's own result
    (``CandidateResult.feasibility``). A multi-pose run uses its summary (``run.summaries``), so
    only a candidate that is feasible across the motion counts. A candidate with no result (its
    pose failed) is ``unassessed``.
    Returns ``(None, reason)`` when a multi-pose run's summaries were not made: the answer is
    unknown, not "none feasible". A run without candidates returns ``({}, None)``.
    """
    ids = [c.id for c in run.case.candidates]
    if not ids:
        return {}, None
    if run.case.scope.solver == "coupled":
        poses = coupled_pose_feasibilities(run)
        if len(poses) == len(run.case.poses) and all(f is Feasibility.FEASIBLE for f in poses):
            whole = Feasibility.FEASIBLE
        elif Feasibility.INFEASIBLE in poses:
            whole = Feasibility.INFEASIBLE
        else:
            whole = Feasibility.UNASSESSED
        return {i: whole for i in ids}, None
    if len(run.case.poses) == 1:
        own = {cr.candidate_id: cr.feasibility for p in run.poses for cr in p.candidates}
        return {i: own.get(i, Feasibility.UNASSESSED) for i in ids}, None
    if "summaries" in run.post_processing:
        return None, f"summaries not made: {run.post_processing['summaries'] or 'unknown failure'}"
    by_summary = {s.candidate_id: s.feasibility for s in run.summaries}
    return {i: by_summary.get(i, Feasibility.UNASSESSED) for i in ids}, None


def feasible_candidates(run: RunResult) -> tuple[list[str] | None, str | None]:
    """The ids of the candidates found feasible (possibly empty), or ``(None, reason)`` if unknown."""
    by_id, reason = candidate_feasibility(run)
    if by_id is None:
        return None, reason
    return [i for i, f in by_id.items() if f is Feasibility.FEASIBLE], None


def build_report(
    run: RunResult,
    *,
    run_id: str,
    started_utc: str,
    finished_utc: str,
    model_identity: dict,
    environment: dict,
    reference: ReferenceRecord | None = None,
) -> dict:
    """Assemble the plain-JSON report for one run.

    ``reference`` is the preserved reference record. It is required when any pose carries a
    ``reference_check`` (ValueError otherwise: no silent null record). With several checks,
    the first one that did not pass is reported, else the first, so a failure is never hidden.

    Schema note: the top-level ``source`` is the demand (backend) source: where the holding
    torques came from. It says nothing about a candidate. Each candidate carries its own
    ``source``, the weaker of its mount and the hardware profile (``feasibility_source``), or
    its declared mount source when it errored.
    """
    case = run.case
    load = case.load
    checks = [p.reference_check for p in run.poses if p.reference_check is not None]
    if checks and reference is None:
        raise ValueError("a pose has a reference_check but no reference record was given")
    ref_check = next((c for c in checks if c.outcome is not Outcome.PASS), None)
    if ref_check is None and checks:
        ref_check = checks[0]
    feasible, feasible_reason = feasible_candidates(run)
    report = {
        "schema": REPORT_SCHEMA,
        "run_id": run_id,
        "started_utc": started_utc,
        "finished_utc": finished_utc,
        "execution": run.execution,
        "partial": run.partial,
        "n_failed_poses": run.n_failed_poses,
        "source": run.source,
        "hardware_source": case.hardware.source if case.hardware is not None else None,
        "input_snapshot": case.raw,
        "input_sha256": input_sha256(case.raw),
        "load": None
        if load is None
        else {
            "body": load.body,
            "point_local_m": load.point_local_m,
            "force_frame": load.force_frame,
            "force_input_N": load.force_N,
            "source": load.source,
        },
        "units": dict(UNITS),
        "coordinate_order": list(case.scope.demand_coordinates),
        "model": model_identity,
        "code_environment": environment,
        "pose_set": pose_set_record(case),
        "poses": run.poses,
        "summaries": run.summaries,
        "comparison": run.comparison,
        "post_processing": post_processing_record(run),
        # Candidates feasible (single pose: their own result; several poses: their summary;
        # coupled: every actuator when the set is feasible at every pose, else none).
        # ``null`` with a reason only when the summaries were not made. The CLI head line is
        # decided from the same function, so ``OK:`` never sits over an empty list.
        "feasible_candidates": feasible,
        "feasible_candidates_reason": feasible_reason,
        "coupled_warnings": run.coupled_warnings,
        "reference_comparison": None
        if ref_check is None
        else {"source": Source.REFERENCE, "record": reference, "check": ref_check},
        # Why a declared reference was not compared (null: none declared, or it was compared).
        # ``reference_comparison`` is null in both cases; this is the reason beside that null.
        "reference_uncompared": run.reference_uncompared,
        "physical_validation": "unassessed",
        # The physical-review checks (collision, clearance, ...), listed in every report, also
        # one with no candidates. ``scope_exclusions`` is the case's modelling exclusions.
        "unmodelled_checks": [
            {"name": c.name, "outcome": c.outcome, "reason": c.reason} for c in unmodelled_checks()
        ],
        "scope_exclusions": [
            {"name": item, "outcome": Outcome.UNASSESSED, "reason": Reason.NOT_MODELLED}
            for item in case.scope.exclusions
        ],
        "logs": list(run.logs),
    }
    return to_jsonable(report)


# ------------------------------------------------------------------ CSV


def _cell(value: Any) -> str:
    value = to_jsonable(value)
    if value is None:
        return ""
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, float):
        return "0" if value == 0.0 else repr(value)
    if isinstance(value, (dict, list)):
        return json.dumps(value, ensure_ascii=False, allow_nan=False)
    return str(value)


def _check_unknown_rows(rows: list[dict]) -> None:
    """An unknown (None) value must say why: non-empty status and reason."""
    for i, r in enumerate(rows):
        if r.get("value") is None and not (_cell(r.get("status")) and _cell(r.get("reason"))):
            raise ValueError(
                f"per_pose row {i}: a null value needs a non-empty status and reason "
                f"(unknown is never written without a reason)"
            )


def _check_series_rows(rows: list[dict]) -> None:
    """An empty numeric cell in a series row must say why: a status that names the reason
    (never empty, never ``ok``). Unknown is never written without a reason."""
    for i, r in enumerate(rows):
        unknown = any(
            k in r and (r[k] is None or r[k] == "") for k in ("force_N", "length_m", "residual_Nm")
        )
        status = _cell(r.get("status"))
        if unknown and status in ("", STATUS_OK):
            raise ValueError(
                f"series row {i}: an empty numeric cell needs a status that names the reason "
                f"(unknown is never written without a reason)"
            )


def _write_csv(path: Path, fieldnames: list[str], rows: list[dict]) -> None:
    if not fieldnames:
        path.write_bytes(b"")
        return
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(
            f, fieldnames=fieldnames, restval="", extrasaction="raise", lineterminator="\n"
        )
        writer.writeheader()
        for r in rows:
            writer.writerow({k: _cell(v) for k, v in r.items()})
        f.flush()
        os.fsync(f.fileno())


def _union_keys(rows: list[dict]) -> list[str]:
    keys: dict[str, None] = {}
    for r in rows:
        for k in r:
            keys.setdefault(k, None)
    return list(keys)


# ------------------------------------------------------------------ bundle


def _write_text(path: Path, text: str) -> None:
    with open(path, "w", newline="", encoding="utf-8") as f:
        f.write(text)
        f.flush()
        os.fsync(f.fileno())


def write_bundle(
    report: dict, out_root: Path, csv_rows: list[dict], series_rows: list[dict]
) -> Path:
    """Write ``out_root/<run_id>`` atomically and return it.

    Files go to ``out_root/.tmp-<run_id>`` first (report.json, per_pose.csv, series.csv, and
    COMPLETE.json last, only when the run completed), then the directory is renamed into
    place. An existing target or an existing temp dir is never touched (OUTPUT_EXISTS; the
    temp dir may belong to another process). A failure removes only the temp dir this call
    created.
    """
    run_id = report.get("run_id")
    if (
        not isinstance(run_id, str)
        or run_id in ("", ".", "..")
        or any(c in run_id for c in "/\\:")
        or Path(run_id).name != run_id
    ):
        raise GripLabError(Reason.INVALID_INPUT, f"unsafe run_id {run_id!r}", "run_id")
    out_root = Path(out_root)
    target = out_root / run_id
    if os.path.lexists(target):
        raise GripLabError(Reason.OUTPUT_EXISTS, f"result directory already exists: {target}")

    # Serialise everything in memory first so a bad value fails before anything is written.
    report_text = _dumps(report, indent=2) + "\n"
    _check_unknown_rows(csv_rows)
    _check_series_rows(series_rows)
    out_root.mkdir(parents=True, exist_ok=True)
    tmp = out_root / f".tmp-{run_id}"
    try:
        tmp.mkdir()  # fails if it exists, so cleanup below only ever removes our own dir
    except FileExistsError:
        raise GripLabError(
            Reason.OUTPUT_EXISTS, f"temporary result directory already exists: {tmp}", "run_id"
        ) from None
    try:
        _write_text(tmp / "report.json", report_text)
        _write_csv(tmp / "per_pose.csv", list(PER_POSE_COLUMNS), csv_rows)
        _write_csv(tmp / "series.csv", _union_keys(series_rows), series_rows)
        if report.get("execution") == "completed":
            manifest = {
                "run_id": run_id,
                "partial": report.get("partial"),
                "n_failed_poses": report.get("n_failed_poses"),
                "files": {
                    name: hashlib.sha256((tmp / name).read_bytes()).hexdigest()
                    for name in _BUNDLE_FILES
                },
            }
            _write_text(tmp / "COMPLETE.json", _dumps(manifest, indent=2) + "\n")
        if os.path.lexists(target):  # re-check just before the rename
            raise GripLabError(Reason.OUTPUT_EXISTS, f"result directory already exists: {target}")
        try:
            os.replace(tmp, target)
        except OSError as exc:
            if os.path.lexists(target):  # another process created the target after our check
                raise GripLabError(
                    Reason.OUTPUT_EXISTS, f"result directory already exists: {target}", "run_id"
                ) from exc
            raise
    except BaseException:
        shutil.rmtree(tmp, ignore_errors=True)
        raise
    return target
