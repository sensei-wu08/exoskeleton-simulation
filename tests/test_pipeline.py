"""Load-only pipeline (G10.1, G10.2): preflight, per-pose isolation, execution states, rows."""
import copy
import json
import subprocess
import sys
from pathlib import Path

import pytest

from griplab.core.analytic import PlanarFinger
from griplab.core.case import parse_case
from griplab.core.states import Check, Execution, GripLabError, Outcome, Reason, Source
from griplab.pipeline import per_pose_rows, preflight, resolve_reference, run_pipeline
from griplab.report import PER_POSE_COLUMNS, input_sha256
from griplab.results import RunResult

FIXTURE = Path(__file__).parent / "fixtures" / "analytic_case.json"
ZERO = {"MCP2_flex": 0, "PIP_flex": 0, "DIP_flex": 0}
ORIGINAL_MODEL_SHA = "66488a7819cecac562bda9c59b935c1e4c7b78c7bdb21d2ef44e23f6198c1996"


def raw_case() -> dict:
    return json.loads(FIXTURE.read_text(encoding="utf-8"))


def analytic_case_with_poses(poses: list[dict], **overrides):
    raw = raw_case()
    raw["poses"] = [
        {"id": f"p{i}", "unit": "deg", "time_s": None, "values": v} for i, v in enumerate(poses)
    ]
    for dotted, value in overrides.items():
        node = raw
        *parents, last = dotted.split(".")
        for key in parents:
            node = node[key]
        node[last] = value
    return parse_case(raw)


def two_pose_case():
    return analytic_case_with_poses([dict(ZERO), {"MCP2_flex": 0, "PIP_flex": 0}])  # 2nd missing DIP


# ------------------------------------------------------------------ the brief's test


def test_pipeline_partial_failure_keeps_other_poses():
    run = run_pipeline(two_pose_case(), PlanarFinger())
    assert run.execution is Execution.COMPLETED
    assert run.poses[0].demand.holding_Nm == pytest.approx((0.080, 0.035, 0.010), abs=1e-9)
    assert run.poses[1].error is Reason.MISSING_FIELD and run.poses[1].demand is None
    assert run.partial is True and run.n_failed_poses == 1


# ------------------------------------------------------------------ run states


def test_clean_run_is_completed_and_not_partial():
    run = run_pipeline(analytic_case_with_poses([dict(ZERO)]), PlanarFinger())
    assert run.execution is Execution.COMPLETED and not run.partial
    assert run.source is Source.SYNTHETIC_FIXTURE
    assert run.poses[0].error is None and run.poses[0].message is None
    assert run.poses[0].actual_rad == {"MCP2_flex": 0.0, "PIP_flex": 0.0, "DIP_flex": 0.0}
    assert run.summaries == [] and run.comparison is None


def test_failed_pose_message_is_recorded():
    run = run_pipeline(two_pose_case(), PlanarFinger())
    assert "DIP_flex" in run.poses[1].message


def test_every_pose_failing_is_failed_not_partial_completed():
    bad = {"MCP2_flex": 0, "PIP_flex": 0}
    run = run_pipeline(analytic_case_with_poses([bad, dict(bad)]), PlanarFinger())
    assert run.execution is Execution.FAILED
    assert run.n_failed_poses == 2
    assert all(p.error is Reason.MISSING_FIELD for p in run.poses)
    assert any("every pose failed" in line for line in run.logs)


def test_each_pose_starts_from_its_own_values():
    # The failed pose must not inherit the previous pose's DIP value.
    run = run_pipeline(
        analytic_case_with_poses(
            [{"MCP2_flex": 0, "PIP_flex": 0, "DIP_flex": 30}, {"MCP2_flex": 0, "PIP_flex": 0}]
        ),
        PlanarFinger(),
    )
    assert run.poses[0].error is None
    assert run.poses[1].error is Reason.MISSING_FIELD and run.poses[1].demand is None


def test_candidates_are_not_evaluated_and_the_log_says_so():
    case = analytic_case_with_poses([dict(ZERO)])
    assert len(case.candidates) == 1
    run = run_pipeline(case, PlanarFinger())
    assert all(p.candidates == [] and p.coupled is None for p in run.poses)
    assert "1 candidate(s) not evaluated: candidate evaluation arrives in a later version" in run.logs


def test_no_candidate_log_line_without_candidates():
    case = analytic_case_with_poses([dict(ZERO)], candidates=[])
    run = run_pipeline(case, PlanarFinger())
    assert not any("not evaluated" in line for line in run.logs)


def test_load_unknown_is_a_demand_not_an_error():
    case = analytic_case_with_poses([dict(ZERO)], load=None)
    run = run_pipeline(case, PlanarFinger())
    assert run.execution is Execution.COMPLETED and run.poses[0].error is None
    assert run.poses[0].demand.holding_Nm is None
    assert run.poses[0].demand.reason is Reason.LOAD_UNKNOWN


class _Boom(PlanarFinger):
    def __init__(self, exc, on_call):
        super().__init__()
        self._exc, self._on_call, self._calls = exc, on_call, 0

    def set_pose(self, values_rad, *, check_range=True):
        if check_range:  # only the pipeline's own pose calls, not finite-difference ones
            self._calls += 1
            if self._calls == self._on_call:
                raise self._exc
        return super().set_pose(values_rad, check_range=check_range)


def test_unexpected_exception_is_failed_with_text_in_logs():
    case = analytic_case_with_poses([dict(ZERO), dict(ZERO)])
    run = run_pipeline(case, _Boom(RuntimeError("kaboom"), 2))
    assert run.execution is Execution.FAILED
    assert any("RuntimeError" in line and "kaboom" in line for line in run.logs)
    assert len(run.poses) == 1  # the first pose is kept


def test_poses_not_run_are_named_in_the_logs_after_an_unexpected_exception():
    case = analytic_case_with_poses([dict(ZERO), dict(ZERO), dict(ZERO)])
    run = run_pipeline(case, _Boom(RuntimeError("kaboom"), 2))
    assert "poses not run: p1, p2" in run.logs


def test_poses_not_run_are_named_in_the_logs_after_a_cancel():
    case = analytic_case_with_poses([dict(ZERO), dict(ZERO), dict(ZERO)])
    run = run_pipeline(case, _Boom(KeyboardInterrupt(), 3))
    assert "poses not run: p2" in run.logs


def test_no_poses_not_run_line_when_every_pose_ran():
    run = run_pipeline(two_pose_case(), PlanarFinger())
    assert not any("not run" in line for line in run.logs)


def test_keyboard_interrupt_is_failed_and_cancelled():
    case = analytic_case_with_poses([dict(ZERO), dict(ZERO)])
    run = run_pipeline(case, _Boom(KeyboardInterrupt(), 2))
    assert run.execution is Execution.FAILED
    assert Reason.CANCELLED.value in run.logs and len(run.poses) == 1


# ------------------------------------------------------------------ preflight


def test_preflight_ok():
    preflight(analytic_case_with_poses([dict(ZERO)]), PlanarFinger())


@pytest.mark.parametrize(
    "overrides, reason",
    [
        ({"load.body": "Iphalanx9"}, Reason.BODY_NOT_FOUND),
        ({"load.force_frame": "iphalanx3"}, Reason.BODY_NOT_FOUND),
        ({"scope.demand_coordinates": ["MCP2_flex", "PIP_flex", "DIP_flexx"]},
         Reason.COORDINATE_NOT_FOUND),
    ],
)
def test_preflight_name_typos(overrides, reason):
    case = analytic_case_with_poses([dict(ZERO)], **overrides)
    with pytest.raises(GripLabError) as e:
        preflight(case, PlanarFinger())
    assert e.value.reason is reason


def test_preflight_candidate_body():
    raw = raw_case()
    raw["candidates"][0]["b"]["body"] = "Iphalanx7"
    with pytest.raises(GripLabError) as e:
        preflight(parse_case(raw), PlanarFinger())
    assert e.value.reason is Reason.BODY_NOT_FOUND and e.value.field == "candidates[0].b.body"


def test_preflight_dependent_coordinate():
    class TwoIndependent(PlanarFinger):
        def independent_coordinates(self):
            return ("MCP2_flex", "PIP_flex")

    with pytest.raises(GripLabError) as e:
        preflight(analytic_case_with_poses([dict(ZERO)]), TwoIndependent())
    assert e.value.reason is Reason.DEPENDENT_COORDINATE


def test_preflight_runs_before_any_pose():
    case = analytic_case_with_poses([dict(ZERO)], **{"load.force_frame": "iphalanx3"})
    with pytest.raises(GripLabError) as e:
        run_pipeline(case, _Boom(RuntimeError("never"), 1))  # would fail the run if a pose ran
    assert e.value.reason is Reason.BODY_NOT_FOUND


def test_preflight_skips_load_checks_without_a_load():
    preflight(analytic_case_with_poses([dict(ZERO)], load=None), PlanarFinger())


# ------------------------------------------------------------------ reference


def test_resolve_reference_none_when_not_declared():
    assert resolve_reference(analytic_case_with_poses([dict(ZERO)])) is None


def test_resolve_reference_loads_record_when_declared():
    # model.reference_sha256 is the hash of the model the reference came from (the lead's
    # original wrist.osim), not of the reference file.
    case = analytic_case_with_poses([dict(ZERO)], **{"model.reference_sha256": ORIGINAL_MODEL_SHA})
    ref = resolve_reference(case)
    assert ref.case_id == "wrist-pip-static-001" and ref.file_sha256 != ORIGINAL_MODEL_SHA


def test_resolve_reference_accepts_upper_case_declared_hash():
    case = analytic_case_with_poses(
        [dict(ZERO)], **{"model.reference_sha256": ORIGINAL_MODEL_SHA.upper()}
    )
    assert resolve_reference(case) is not None


def test_resolve_reference_rejects_a_different_declared_model_hash():
    case = analytic_case_with_poses([dict(ZERO)], **{"model.reference_sha256": "66" * 32})
    with pytest.raises(GripLabError) as err:
        resolve_reference(case)
    assert err.value.reason is Reason.INVALID_INPUT
    assert err.value.field == "model.reference_sha256"
    assert ORIGINAL_MODEL_SHA in err.value.message


def test_analytic_run_never_gets_a_reference_check():
    case = analytic_case_with_poses([dict(ZERO)], **{"model.reference_sha256": ORIGINAL_MODEL_SHA})
    run = run_pipeline(case, PlanarFinger())
    assert run.poses[0].reference_check is None


def test_declared_reference_not_compared_on_analytic_says_why():
    case = analytic_case_with_poses([dict(ZERO)], **{"model.reference_sha256": ORIGINAL_MODEL_SHA})
    run = run_pipeline(case, PlanarFinger())
    assert (
        "reference declared but not compared: backend source is synthetic_fixture, not computed"
        in run.logs
    )


def test_no_reference_line_when_no_reference_is_declared():
    run = run_pipeline(analytic_case_with_poses([dict(ZERO)]), PlanarFinger())
    assert not any("reference declared" in line for line in run.logs)


class _ComputedFinger(PlanarFinger):
    source = Source.COMPUTED


def test_declared_reference_not_compared_when_no_pose_matches_says_why():
    case = analytic_case_with_poses([dict(ZERO)], **{"model.reference_sha256": ORIGINAL_MODEL_SHA})
    run = run_pipeline(case, _ComputedFinger())
    assert run.poses[0].reference_check is None
    assert "reference declared but not compared: no pose matches the reference case exactly" in run.logs


@pytest.mark.opensim
def test_first_case_gets_a_passing_reference_check(fresh_backend, first_case):
    run = run_pipeline(first_case, fresh_backend)
    assert run.execution is Execution.COMPLETED and run.source is Source.COMPUTED
    chk = run.poses[0].reference_check
    assert isinstance(chk, Check) and chk.outcome is Outcome.PASS


# ------------------------------------------------------------------ rows


def rows_for(run: RunResult):
    return per_pose_rows(run, input_sha256(run.case.raw))


def test_per_pose_rows_columns_and_values():
    run = run_pipeline(analytic_case_with_poses([dict(ZERO)]), PlanarFinger())
    rows = rows_for(run)
    assert all(tuple(r) == PER_POSE_COLUMNS for r in rows)
    by_output = {r["output"]: r for r in rows}
    assert set(by_output) == {
        "holding_torque:MCP2_flex", "holding_torque:PIP_flex", "holding_torque:DIP_flex",
        "assistance_target:PIP_flex",
    }
    hold = by_output["holding_torque:PIP_flex"]
    assert hold["value"] == pytest.approx(0.035, abs=1e-9)
    assert hold["unit"] == "N·m" and hold["status"] == "ok" and hold["reason"] == ""
    assert hold["case_id"] == run.case.case_id and hold["pose_id"] == "p0"
    assert hold["candidate_id"] == "" and hold["source"] == "synthetic_fixture"
    assert hold["input_sha256"] == input_sha256(run.case.raw)
    assert by_output["assistance_target:PIP_flex"]["value"] == pytest.approx(0.035, abs=1e-9)


def test_per_pose_rows_unknown_is_null_with_reason():
    case = analytic_case_with_poses([dict(ZERO)], load=None)
    rows = rows_for(run_pipeline(case, PlanarFinger()))
    assert rows and all(r["value"] is None for r in rows)
    assert all(r["status"] == "unassessed" and r["reason"] == "load_unknown" for r in rows)


def test_per_pose_rows_unresolved_assistance_only_target_row_is_null():
    case = analytic_case_with_poses(
        [dict(ZERO)], **{"scope.human_contribution_Nm": {"PIP_flex": None}}
    )
    rows = {r["output"]: r for r in rows_for(run_pipeline(case, PlanarFinger()))}
    assert rows["holding_torque:PIP_flex"]["value"] == pytest.approx(0.035, abs=1e-9)
    t = rows["assistance_target:PIP_flex"]
    assert t["value"] is None and t["status"] == "unassessed"
    assert t["reason"] == "assistance_unresolved"


def _with_check(check):
    run = run_pipeline(analytic_case_with_poses([dict(ZERO)]), PlanarFinger())
    run.poses[0].reference_check = check
    return [r for r in rows_for(run) if r["output"] == "reference_regression"]


def test_per_pose_rows_pass_reference_check_has_a_row():
    (r,) = _with_check(Check("reference_regression", Outcome.PASS, 0.0, 1e-9, "N·m"))
    assert r["candidate_id"] == "" and r["pose_id"] == "p0"
    assert r["value"] == 0.0 and r["unit"] == "N·m" and r["status"] == "pass"
    assert r["reason"] == "" and r["source"] == "synthetic_fixture"


def test_per_pose_rows_failed_reference_check_row_carries_the_difference():
    chk = Check("reference_regression", Outcome.FAIL, 0.02, 1e-9, "N·m", Reason.REFERENCE_MISMATCH, "x")
    (r,) = _with_check(chk)
    assert r["value"] == 0.02 and r["status"] == "fail" and r["reason"] == "reference_mismatch"
    assert r["source"] == "synthetic_fixture"


def test_per_pose_rows_regression_row_takes_the_runs_source_not_reference():
    run = run_pipeline(analytic_case_with_poses([dict(ZERO)]), _ComputedFinger())
    run.poses[0].reference_check = Check("reference_regression", Outcome.PASS, 0.0, 1e-9, "N·m")
    assert {r["source"] for r in rows_for(run)} == {"computed"}


def test_per_pose_rows_unknown_reference_check_value_is_null():
    chk = Check("reference_regression", Outcome.NOT_APPLICABLE, reason=Reason.LOAD_UNKNOWN)
    (r,) = _with_check(chk)
    assert r["value"] is None and r["status"] == "not_applicable" and r["reason"] == "load_unknown"


def test_per_pose_rows_no_reference_row_without_a_check():
    run = run_pipeline(analytic_case_with_poses([dict(ZERO)]), PlanarFinger())
    assert all(r["output"] != "reference_regression" for r in rows_for(run))


def test_per_pose_rows_failed_pose_has_one_failed_row():
    rows = rows_for(run_pipeline(two_pose_case(), PlanarFinger()))
    failed = [r for r in rows if r["pose_id"] == "p1"]
    assert len(failed) == 1
    (r,) = failed
    assert r["value"] is None and r["status"] == "failed" and r["reason"] == "missing_field"
    assert r["output"] == "pose" and r["candidate_id"] == ""


def test_pipeline_module_does_not_import_opensim():
    code = (
        "import sys, griplab.pipeline; "
        "bad = [m for m in sys.modules if m == 'opensim' or m.startswith('griplab.osim')]; "
        "print(bad)"
    )
    done = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
    assert done.returncode == 0 and done.stdout.strip() == "[]", done.stdout + done.stderr


def test_case_is_not_mutated():
    case = two_pose_case()
    before = copy.deepcopy(case.raw)
    run_pipeline(case, PlanarFinger())
    assert case.raw == before


def test_row_reasons_do_not_depend_on_one_shared_demand_reason():
    import dataclasses

    run = run_pipeline(analytic_case_with_poses([dict(ZERO)], load=None), PlanarFinger())
    pose = run.poses[0]
    # a demand whose single reason disagrees with what is actually unknown
    pose.demand = dataclasses.replace(pose.demand, reason=Reason.ASSISTANCE_UNRESOLVED)
    rows = {r["output"]: r for r in rows_for(run)}
    assert rows["holding_torque:PIP_flex"]["reason"] == "load_unknown"
    assert rows["assistance_target:PIP_flex"]["reason"] == "load_unknown"

    run = run_pipeline(analytic_case_with_poses([dict(ZERO)]), PlanarFinger())
    pose = run.poses[0]
    pose.demand = dataclasses.replace(pose.demand, reason=Reason.LOAD_UNKNOWN, assistance_Nm=(None,))
    rows = {r["output"]: r for r in rows_for(run)}
    assert rows["holding_torque:PIP_flex"]["reason"] == ""
    assert rows["assistance_target:PIP_flex"]["reason"] == "assistance_unresolved"


def test_declared_reference_says_the_matching_pose_failed_when_it_did(monkeypatch):
    from griplab import pipeline

    monkeypatch.setattr(pipeline, "reference_applies", lambda *a, **k: True)
    case = analytic_case_with_poses(
        [{"MCP2_flex": 0, "PIP_flex": 0}],  # missing DIP: the pose fails
        **{"model.reference_sha256": ORIGINAL_MODEL_SHA},
    )
    run = run_pipeline(case, _ComputedFinger())
    assert run.poses[0].error is Reason.MISSING_FIELD and run.poses[0].reference_check is None
    assert "reference declared but not compared: the matching pose(s) failed" in run.logs
    assert not any("no pose matches" in line for line in run.logs)
