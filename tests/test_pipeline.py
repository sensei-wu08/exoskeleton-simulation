"""The pipeline: preflight, per-pose isolation, execution states, rows, candidate results and sweep summaries."""
import copy
import dataclasses
import json
import subprocess
import sys
from pathlib import Path

import pytest

from griplab.core.analytic import PlanarFinger
from griplab.core.case import parse_case
from griplab.core.sweep import CandidateSummary
from griplab.core.states import (
    Check, Execution, Feasibility, GripLabError, Outcome, Reason, Source,
)
from griplab.pipeline import per_pose_rows, preflight, resolve_reference, run_pipeline
from griplab.report import PER_POSE_COLUMNS, input_sha256
from griplab.results import RunResult
from fixtures.helpers import (
    BoomFinger, ComputedFinger, PoseCountingFinger, SkewedJacobianFinger, set_dotted,
)
from fixtures.planar import FLIP_GRID, make_endpoints_coincident, sweep_raw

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
    return parse_case(set_dotted(raw, overrides))


def two_pose_case():
    return analytic_case_with_poses([dict(ZERO), {"MCP2_flex": 0, "PIP_flex": 0}])  # 2nd missing DIP


# ------------------------------------------------------------------ a failed pose does not stop the run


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
    assert len(run.summaries) == 1  # one summary per candidate
    assert run.comparison.ranked == ("planar-1",) and run.comparison.label == "best among tested candidates"
    assert isinstance(run.summaries[0], CandidateSummary)
    assert run.summaries[0].candidate_id == "planar-1"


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


def test_every_pose_evaluates_each_candidate_on_its_own_not_coupled():
    case = analytic_case_with_poses([dict(ZERO)])
    assert len(case.candidates) == 1
    run = run_pipeline(case, PlanarFinger())
    assert all(len(p.candidates) == 1 and p.coupled is None for p in run.poses)


def test_a_case_without_candidates_still_runs_its_poses_with_no_candidate_results():
    case = analytic_case_with_poses([dict(ZERO)], candidates=[])
    run = run_pipeline(case, PlanarFinger())
    assert run.poses[0].candidates == []


def test_load_unknown_is_a_demand_not_an_error():
    case = analytic_case_with_poses([dict(ZERO)], load=None)
    run = run_pipeline(case, PlanarFinger())
    assert run.execution is Execution.COMPLETED and run.poses[0].error is None
    assert run.poses[0].demand.holding_Nm is None
    assert run.poses[0].demand.reason is Reason.LOAD_UNKNOWN


def test_unexpected_exception_is_failed_with_text_in_logs():
    case = analytic_case_with_poses([dict(ZERO), dict(ZERO)])
    run = run_pipeline(case, BoomFinger(RuntimeError("kaboom"), 2))
    assert run.execution is Execution.FAILED
    assert any("RuntimeError" in line and "kaboom" in line for line in run.logs)
    assert len(run.poses) == 1  # the first pose is kept


def test_poses_not_run_are_named_in_the_logs_after_an_unexpected_exception():
    case = analytic_case_with_poses([dict(ZERO), dict(ZERO), dict(ZERO)])
    run = run_pipeline(case, BoomFinger(RuntimeError("kaboom"), 2))
    assert "poses not run: p1, p2" in run.logs


def test_poses_not_run_are_named_in_the_logs_after_a_cancel():
    case = analytic_case_with_poses([dict(ZERO), dict(ZERO), dict(ZERO)])
    run = run_pipeline(case, BoomFinger(KeyboardInterrupt(), 3))
    assert "poses not run: p2" in run.logs


def test_no_poses_not_run_line_when_every_pose_ran():
    run = run_pipeline(two_pose_case(), PlanarFinger())
    assert not any("not run" in line for line in run.logs)


def test_keyboard_interrupt_is_failed_and_cancelled():
    case = analytic_case_with_poses([dict(ZERO), dict(ZERO)])
    run = run_pipeline(case, BoomFinger(KeyboardInterrupt(), 2))
    assert run.execution is Execution.FAILED
    assert Reason.CANCELLED.value in run.logs and len(run.poses) == 1


# ------------------------------------------------------------------ preflight


def test_preflight_ok():
    backend = PoseCountingFinger()
    assert preflight(analytic_case_with_poses([dict(ZERO)]), backend) is None
    assert backend.set_pose_calls == 0  # a name check, never a pose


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
        run_pipeline(case, BoomFinger(RuntimeError("never"), 1))  # would fail the run if a pose ran
    assert e.value.reason is Reason.BODY_NOT_FOUND


def test_preflight_skips_load_checks_without_a_load():
    backend = PoseCountingFinger()
    assert preflight(analytic_case_with_poses([dict(ZERO)], load=None), backend) is None
    assert backend.set_pose_calls == 0


def test_preflight_refuses_a_misspelt_pose_coordinate_before_any_pose_runs():
    case = analytic_case_with_poses([{"MCP2_flex": 0, "PIP_flx": 0, "DIP_flex": 0}, dict(ZERO)])
    backend = PoseCountingFinger()
    with pytest.raises(GripLabError) as e:
        run_pipeline(case, backend)
    assert e.value.reason is Reason.COORDINATE_NOT_FOUND
    assert e.value.field == "poses[0].values.PIP_flx"
    assert backend.set_pose_calls == 0


def test_a_misspelt_base_pose_coordinate_stops_a_19_by_19_grid_once_before_any_pose_runs():
    step = {"start": 0, "stop": 90, "step": 5, "unit": "deg"}  # 19 values each
    raw = sweep_raw(
        pose_range={"base": "ref", "mode": "independent_grid",
                    "vary": {"MCP2_flex": dict(step), "DIP_flex": dict(step)}},
        poses=[{"id": "ref", "unit": "deg", "time_s": None, "values": dict(ZERO, PIP_flx=0)}],
    )
    case = parse_case(raw)
    assert len(case.poses) == 1 + 19 * 19  # exact: pose count
    backend = PoseCountingFinger()
    with pytest.raises(GripLabError) as e:
        run_pipeline(case, backend)
    assert e.value.reason is Reason.COORDINATE_NOT_FOUND
    assert e.value.field == "poses[0].values.PIP_flx"
    assert backend.set_pose_calls == 0


def test_preflight_refuses_a_misspelt_coordinate_in_a_later_pose_with_its_index():
    case = analytic_case_with_poses([dict(ZERO), dict(ZERO, DIP_flexx=0)])
    with pytest.raises(GripLabError) as e:
        preflight(case, PoseCountingFinger())
    assert e.value.reason is Reason.COORDINATE_NOT_FOUND
    assert e.value.field == "poses[1].values.DIP_flexx"


def test_preflight_refuses_a_dependent_pose_coordinate_on_a_backend_that_knows_it():
    class DipDependent(PlanarFinger):
        def independent_coordinates(self):
            return ("MCP2_flex", "PIP_flex")

    case = analytic_case_with_poses(
        [dict(ZERO)], **{"scope.demand_coordinates": ["MCP2_flex", "PIP_flex"]}
    )
    with pytest.raises(GripLabError) as e:
        preflight(case, DipDependent())
    assert e.value.reason is Reason.DEPENDENT_COORDINATE
    assert e.value.field == "poses[0].values.DIP_flex"


def test_preflight_leaves_an_omitted_coordinate_and_an_out_of_range_value_to_the_pose():
    case = analytic_case_with_poses(
        [dict(ZERO), {"MCP2_flex": 0, "PIP_flex": 0}, dict(ZERO, PIP_flex=200)]
    )
    backend = PoseCountingFinger()
    assert preflight(case, backend) is None and backend.set_pose_calls == 0
    run = run_pipeline(case, PlanarFinger())
    assert run.execution is Execution.COMPLETED and run.partial is True
    assert run.poses[0].error is None
    assert run.poses[1].error is Reason.MISSING_FIELD
    assert run.poses[2].error is Reason.INVALID_INPUT
    assert run.n_failed_poses == 2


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


def test_declared_reference_not_compared_when_no_pose_matches_says_why():
    case = analytic_case_with_poses([dict(ZERO)], **{"model.reference_sha256": ORIGINAL_MODEL_SHA})
    run = run_pipeline(case, ComputedFinger())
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
    run = run_pipeline(analytic_case_with_poses([dict(ZERO)], candidates=[]), PlanarFinger())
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
    case = analytic_case_with_poses([dict(ZERO)], load=None, candidates=[])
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
    run = run_pipeline(analytic_case_with_poses([dict(ZERO)], candidates=[]), ComputedFinger())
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
    run = run_pipeline(case, ComputedFinger())
    assert run.poses[0].error is Reason.MISSING_FIELD and run.poses[0].reference_check is None
    assert "reference declared but not compared: the matching pose(s) failed" in run.logs
    assert not any("no pose matches" in line for line in run.logs)


# ------------------------------------------------------------------ sweep summaries


def test_run_summarises_every_candidate():
    case = parse_case(sweep_raw(FLIP_GRID | {"vary": {"PIP_flex": {"start": 0, "stop": 20, "step": 5, "unit": "deg"}}}))
    run = run_pipeline(case, PlanarFinger())
    (s,) = run.summaries
    assert isinstance(s, CandidateSummary) and s.candidate_id == "planar-1"
    assert s.n_poses == 6 and s.n_failed == 0
    assert s.source is Source.SYNTHETIC_FIXTURE  # analytic backend and synthetic hardware
    assert s.speed_reason is Reason.NOT_TIMED
    lengths = [p.candidates[0].geometry.length_m for p in run.poses]
    assert s.stroke_m == pytest.approx(max(lengths) - min(lengths))


def test_a_failed_pose_is_a_failed_placeholder_in_the_summary():
    wide = {"id": "wide", "max_push": 1000, "max_pull": 1000, "force_unit": "N", "min_length": 0,
            "max_length": 1000, "stroke": 1000, "length_unit": "mm", "speed": None,
            "source": "synthetic_test_only"}  # every pose that solves is feasible
    raw = sweep_raw(FLIP_GRID | {"vary": {"PIP_flex": {"start": 80, "stop": 100, "step": 10, "unit": "deg"}}},
                    hardware=wide)
    run = run_pipeline(parse_case(raw), PlanarFinger())  # 100 deg is out of the finger's range
    assert run.poses[-1].error is Reason.INVALID_INPUT
    assert all(p.candidates[0].feasibility is Feasibility.FEASIBLE for p in run.poses[:-1])
    (s,) = run.summaries
    assert s.n_poses == 4 and s.n_failed == 1 and s.feasibility is Feasibility.UNASSESSED
    assert s.source is Source.SYNTHETIC_FIXTURE


def test_untimed_explicit_poses_are_ignored_for_coordinated_speed():
    raw = sweep_raw({"base": "ref", "mode": "coordinated", "samples": 3, "duration_s": 2,
                     "vary": {"PIP_flex": {"start": 0, "stop": 60, "unit": "deg"}}})
    run = run_pipeline(parse_case(raw), PlanarFinger())
    (s,) = run.summaries
    path = [p.candidates[0].geometry.length_m for p in run.poses[1:]]
    expected = max(abs(path[1] - path[0]), abs(path[2] - path[1])) / 1.0
    assert s.max_length_rate_m_per_s == pytest.approx(expected) and s.speed_reason is None


def test_a_coordinated_range_without_a_duration_is_not_timed():
    raw = sweep_raw({"base": "ref", "mode": "coordinated", "samples": 3,
                     "vary": {"PIP_flex": {"start": 0, "stop": 60, "unit": "deg"}}})
    (s,) = run_pipeline(parse_case(raw), PlanarFinger()).summaries
    assert s.max_length_rate_m_per_s is None and s.speed_reason is Reason.NOT_TIMED


# ------------------------------------------------------------------ candidate results and labels

DASH = "—"


def _cand(run, pose=0, k=0):
    return run.poses[pose].candidates[k]


def _outcomes(cr):
    return {c.name: c.outcome for c in cr.checks}


def test_analytic_end_to_end_values():
    run = run_pipeline(analytic_case_with_poses([dict(ZERO)]), PlanarFinger())
    cr = _cand(run)
    assert cr.error is None
    assert cr.solution.force_N == pytest.approx(-3.5) and cr.geometry.length_m == pytest.approx(0.04)
    assert cr.solution.coordinate == "PIP_flex" and cr.solution.direction == "pull"
    assert cr.feasibility is Feasibility.FEASIBLE
    assert cr.geometry.coordinate_order == ("MCP2_flex", "PIP_flex", "DIP_flex")
    assert _outcomes(cr)["collision"] is Outcome.UNASSESSED
    assert [c.name for c in cr.checks][:5] == [
        "direction", "force_limit", "length_range", "residual:PIP_flex", "transmission_vs_dLdq",
    ]
    assert cr.verdict == f"feasible {DASH} synthetic mount, synthetic hardware"


def test_unknown_load_blocks_only_mounting():
    run = run_pipeline(analytic_case_with_poses([dict(ZERO)], load=None), PlanarFinger())
    cr = _cand(run)
    assert run.execution is Execution.COMPLETED and run.poses[0].error is None
    assert cr.feasibility is Feasibility.UNASSESSED and cr.reasons == (Reason.LOAD_UNKNOWN,)
    assert cr.solution.force_N is None and cr.solution.reason is Reason.LOAD_UNKNOWN
    out = _outcomes(cr)
    assert out["direction"] is out["force_limit"] is out["residual:PIP_flex"] is Outcome.UNASSESSED
    assert out["length_range"] is Outcome.PASS  # geometry is known without a load
    assert cr.geometry is not None


def test_unresolved_assistance_blocks_mounting_with_its_own_reason():
    case = analytic_case_with_poses(
        [dict(ZERO)], **{"scope.human_contribution_Nm": {"PIP_flex": None}}
    )
    run = run_pipeline(case, PlanarFinger())
    cr = _cand(run)
    assert run.poses[0].demand.holding_Nm is not None  # load-only results still proceed
    assert cr.feasibility is Feasibility.UNASSESSED
    assert cr.reasons == (Reason.ASSISTANCE_UNRESOLVED,)


def _coincident_case():
    return parse_case(make_endpoints_coincident(raw_case()))


def test_coincident_endpoints_is_a_per_candidate_error():
    run = run_pipeline(_coincident_case(), PlanarFinger())
    cr = _cand(run)
    assert run.execution is Execution.COMPLETED and run.poses[0].error is None
    assert cr.error is Reason.COINCIDENT_ENDPOINTS and "apart" in cr.message
    assert cr.solution is None and cr.feasibility is Feasibility.UNASSESSED


def test_coupled_solver_solves_the_set_instead_of_refusing_each_candidate():
    case = analytic_case_with_poses([dict(ZERO)], **{"scope.solver": "coupled"})
    run = run_pipeline(case, PlanarFinger())
    cr = _cand(run)
    assert cr.error is None and cr.solution is None and cr.feasibility is Feasibility.NOT_APPLICABLE
    assert run.poses[0].coupled is not None and run.poses[0].coupled.status == "exact"


def test_no_hardware_leaves_hardware_limits_unassessed_missing_field():
    run = run_pipeline(analytic_case_with_poses([dict(ZERO)], hardware=None), PlanarFinger())
    cr = _cand(run)
    by = {c.name: c for c in cr.checks}
    assert by["force_limit"].outcome is Outcome.UNASSESSED
    assert by["force_limit"].reason is Reason.MISSING_FIELD
    assert by["length_range"].outcome is Outcome.UNASSESSED
    assert by["length_range"].reason is Reason.MISSING_FIELD
    assert cr.feasibility is Feasibility.UNASSESSED and Reason.MISSING_FIELD in cr.reasons
    assert cr.verdict.endswith("synthetic mount, no hardware profile")


def test_a_failed_cross_check_leaves_the_candidate_unassessed_not_infeasible():
    run = run_pipeline(parse_case(raw_case()), SkewedJacobianFinger())
    cr = run.poses[0].candidates[0]
    assert cr.error is None and cr.geometry.cross_check.outcome is Outcome.FAIL
    by = {c.name: c for c in cr.checks}
    row = by["transmission_vs_dLdq"]
    assert row.outcome is Outcome.UNASSESSED and row.reason is Reason.STEP_CHECK_FAILED
    assert cr.feasibility is Feasibility.UNASSESSED
    assert Reason.STEP_CHECK_FAILED in cr.reasons


def test_an_infeasible_verdict_on_an_untrusted_transmission_names_the_failed_cross_check():
    raw = raw_case()
    raw["hardware"]["max_push"] = raw["hardware"]["max_pull"] = 1
    run = run_pipeline(parse_case(raw), SkewedJacobianFinger())
    cr = run.poses[0].candidates[0]
    assert cr.feasibility is Feasibility.INFEASIBLE
    assert cr.reasons == (Reason.FORCE_LIMIT_EXCEEDED, Reason.STEP_CHECK_FAILED)
    assert "infeasible [force_limit_exceeded, step_check_failed]" in cr.verdict
    by = {r["output"]: r for r in per_pose_rows(run, "h") if r["candidate_id"]}
    row = by["required_force:PIP_flex"]
    assert row["status"] == "infeasible"
    assert row["reason"] == "force_limit_exceeded, step_check_failed"


def test_an_infeasible_verdict_on_a_trusted_transmission_adds_no_cross_check_reason():
    raw = raw_case()
    raw["hardware"]["max_push"] = raw["hardware"]["max_pull"] = 1
    cr = run_pipeline(parse_case(raw), PlanarFinger()).poses[0].candidates[0]
    assert cr.feasibility is Feasibility.INFEASIBLE
    assert cr.reasons == (Reason.FORCE_LIMIT_EXCEEDED,)


def test_forbidden_direction_is_infeasible_at_the_full_force():
    raw = raw_case()
    raw["candidates"][0]["allowed_direction"] = "push"  # the analytic case needs a pull
    cr = _cand(run_pipeline(parse_case(raw), PlanarFinger()))
    assert cr.feasibility is Feasibility.INFEASIBLE
    assert cr.solution.force_N == pytest.approx(-3.5)
    assert cr.solution.produced_Nm == 0.0 and cr.solution.residual_Nm == pytest.approx(0.035)
    assert Reason.DIRECTION_NOT_ALLOWED in cr.reasons
    assert cr.verdict.startswith("infeasible [direction_not_allowed")


def test_force_over_the_rating_is_infeasible_and_not_clamped():
    raw = raw_case()
    raw["hardware"]["max_pull"] = 1
    cr = _cand(run_pipeline(parse_case(raw), PlanarFinger()))
    assert cr.feasibility is Feasibility.INFEASIBLE
    assert cr.solution.force_N == pytest.approx(-3.5)  # the required value, not the rating
    assert cr.reasons == (Reason.FORCE_LIMIT_EXCEEDED,)


class _NoLeverage(PlanarFinger):
    """Endpoint Jacobians are zero on the candidate's bodies: the actuator moves nothing."""

    def point_jacobian(self, body, local, coordinates, step):
        out = super().point_jacobian(body, local, coordinates, step)
        return out * 0.0 if body in ("Iphalanx1", "Iphalanx2") else out


def test_zero_leverage_keeps_its_cause_end_to_end():
    run = run_pipeline(analytic_case_with_poses([dict(ZERO)]), _NoLeverage())
    cr = _cand(run)
    assert cr.error is None and cr.solution.reason is Reason.ZERO_LEVERAGE
    assert cr.solution.force_N is None and cr.feasibility is Feasibility.INFEASIBLE
    assert Reason.ZERO_LEVERAGE in cr.reasons and Reason.ASSISTANCE_UNRESOLVED not in cr.reasons
    by = {c.name: c for c in cr.checks}
    assert by["force_limit"].reason is Reason.ZERO_LEVERAGE  # the real cause, not an invented one
    (row,) = [r for r in rows_for(run) if r["output"] == "required_force:PIP_flex"]
    assert row["value"] is None and row["status"] == "infeasible"
    assert "zero_leverage" in row["reason"]


def test_one_bad_candidate_does_not_stop_the_others():
    raw = raw_case()
    bad = json.loads(json.dumps(make_endpoints_coincident(raw_case())["candidates"][0]))
    bad["id"] = "coincident"
    raw["candidates"] = [bad, raw["candidates"][0]]
    run = run_pipeline(parse_case(raw), PlanarFinger())
    first, second = run.poses[0].candidates
    assert run.execution is Execution.COMPLETED and not run.partial
    assert first.candidate_id == "coincident" and first.error is Reason.COINCIDENT_ENDPOINTS
    assert first.geometry is None and first.feasibility is Feasibility.UNASSESSED
    assert second.error is None and second.feasibility is Feasibility.FEASIBLE
    assert any("1 candidate evaluation(s) failed" in line for line in run.logs)


def test_each_pose_gets_each_candidate():
    case = analytic_case_with_poses([dict(ZERO), {"MCP2_flex": 0, "PIP_flex": 0, "DIP_flex": 30}])
    run = run_pipeline(case, PlanarFinger())
    assert [[c.candidate_id for c in p.candidates] for p in run.poses] == [["planar-1"]] * 2
    assert [c.pose_id for p in run.poses for c in p.candidates] == ["p0", "p1"]


def test_exact_state_is_restored_before_every_candidate_and_after_the_last():
    events = []

    class Spy(PlanarFinger):
        def save_state(self):
            events.append("save")
            return super().save_state()

        def restore_state(self, state):
            events.append("restore")
            super().restore_state(state)

        def point_in_ground(self, body, local):
            if body == "Iphalanx1":  # a candidate's endpoint A (the load is on Iphalanx3)
                events.append(("A", local[0]))
            return super().point_in_ground(body, local)

    raw = raw_case()
    second = json.loads(json.dumps(raw["candidates"][0]))
    second["id"] = "planar-2"
    second["a"]["point_local"] = [0.03, 0.01, 0.0]
    raw["candidates"].append(second)
    run_pipeline(parse_case(raw), Spy())
    firsts = [i for i, e in enumerate(events) if isinstance(e, tuple)]
    for x in (0.025, 0.03):
        i = next(i for i in firsts if events[i][1] == x)
        assert events[i - 1] == "restore"  # nothing else touches the state in between
    assert events[0] == "save" and events[-1] == "restore" and events.count("save") == 1


def test_candidate_result_does_not_depend_on_candidate_order_analytic():
    raw = raw_case()
    second = json.loads(json.dumps(raw["candidates"][0]))
    second["id"] = "planar-2"
    second["a"]["point_local"] = [0.03, 0.01, 0.0]
    raw["candidates"] = [raw["candidates"][0], second]
    fwd = run_pipeline(parse_case(raw), PlanarFinger()).poses[0].candidates
    raw["candidates"].reverse()
    rev = run_pipeline(parse_case(raw), PlanarFinger()).poses[0].candidates
    by_id = {c.candidate_id: c for c in rev}
    for c in fwd:
        assert c.geometry == by_id[c.candidate_id].geometry
        assert c.solution == by_id[c.candidate_id].solution


def test_candidate_rows_in_per_pose_csv():
    run = run_pipeline(analytic_case_with_poses([dict(ZERO)]), PlanarFinger())
    rows = [r for r in rows_for(run) if r["candidate_id"] == "planar-1"]
    by = {r["output"]: r for r in rows}
    assert set(by) == {
        "required_force:PIP_flex", "residual_torque:PIP_flex", "actuator_length",
        "transmission:MCP2_flex", "transmission:PIP_flex", "transmission:DIP_flex",
    }
    f = by["required_force:PIP_flex"]
    assert f["value"] == pytest.approx(-3.5) and f["unit"] == "N" and f["status"] == "feasible"
    assert f["source"] == "synthetic_fixture" and f["pose_id"] == "p0"
    assert by["actuator_length"]["value"] == pytest.approx(0.04) and by["actuator_length"]["unit"] == "m"
    assert all(tuple(r) == PER_POSE_COLUMNS for r in rows)


def test_candidate_rows_unknown_have_status_and_reason():
    run = run_pipeline(analytic_case_with_poses([dict(ZERO)], load=None), PlanarFinger())
    by = {r["output"]: r for r in rows_for(run) if r["candidate_id"]}
    for out in ("required_force:PIP_flex", "residual_torque:PIP_flex"):
        assert by[out]["value"] is None
        assert by[out]["status"] == "unassessed" and by[out]["reason"] == "load_unknown"
    assert by["actuator_length"]["value"] is not None


def test_candidate_error_row_is_failed_with_reason():
    run = run_pipeline(_coincident_case(), PlanarFinger())
    (r,) = [r for r in rows_for(run) if r["candidate_id"]]
    assert r["output"] == "candidate" and r["value"] is None
    assert r["status"] == "failed" and r["reason"] == "coincident_endpoints"
    assert r["source"] == "synthetic_fixture"


def test_candidate_rows_refuse_a_candidate_with_neither_geometry_nor_source():
    # Every producer sets ``source``; a hand-built result without geometry or source must raise
    # a clear error, not write a row with a None mount.
    from griplab.results import CandidateResult

    run = run_pipeline(analytic_case_with_poses([dict(ZERO)]), PlanarFinger())
    pose = run.poses[0]
    bad = CandidateResult("planar-1", pose.pose_id, error=Reason.COINCIDENT_ENDPOINTS)
    assert bad.geometry is None and bad.source is None
    run.poses = [dataclasses.replace(pose, candidates=[bad])]
    with pytest.raises(AssertionError, match=r"planar-1.*no geometry and no source"):
        rows_for(run)


def test_report_candidates_have_geometry_solution_checks_and_sources():
    from griplab.report import to_jsonable

    run = run_pipeline(analytic_case_with_poses([dict(ZERO)]), PlanarFinger())
    cand = to_jsonable(run.poses[0])["candidates"][0]
    assert cand["geometry"]["source"] == "synthetic_fixture"
    assert cand["geometry"]["coordinate_order"] == ["MCP2_flex", "PIP_flex", "DIP_flex"]
    assert cand["solution"]["direction"] == "pull" and cand["feasibility"] == "feasible"
    assert cand["verdict"] == f"feasible {DASH} synthetic mount, synthetic hardware"
    assert cand["reasons"] == [] and cand["error"] is None
    assert "collision" in {c["name"] for c in cand["checks"]}


def test_candidate_verdict_never_says_computed_for_a_synthetic_mount():
    run = run_pipeline(analytic_case_with_poses([dict(ZERO)]), ComputedFinger())
    cr = _cand(run)
    assert cr.geometry.source is Source.SYNTHETIC_FIXTURE
    assert "computed" not in cr.verdict and "synthetic mount" in cr.verdict
    # the load rows say computed (that is the run's source); the candidate rows say what the mount is
    by_cand = {r["source"] for r in rows_for(run) if r["candidate_id"]}
    assert by_cand == {"synthetic_fixture"}


@pytest.mark.opensim
def test_real_model_candidate_numbers_do_not_depend_on_candidate_order(lm):
    from fixtures.seeds import DIP_DORSAL
    from model_helpers import backend_for, model_copy

    path = Path(__file__).parents[1] / "cases" / "first_case_pip_synthetic.json"
    raw = json.loads(path.read_text(encoding="utf-8"))
    dip = json.loads(json.dumps(raw["candidates"][0]))
    dip["id"] = "dip-dorsal"
    dip["a"] = {"body": DIP_DORSAL.a.body, "point_local": list(DIP_DORSAL.a.point_local_m), "unit": "m"}
    dip["b"] = {"body": DIP_DORSAL.b.body, "point_local": list(DIP_DORSAL.b.point_local_m), "unit": "m"}
    raw["candidates"] = [raw["candidates"][0], dip]
    fwd = run_pipeline(parse_case(raw), backend_for(lm, model_copy(lm))).poses[0].candidates
    raw["candidates"].reverse()
    rev = run_pipeline(parse_case(raw), backend_for(lm, model_copy(lm))).poses[0].candidates
    assert [c.error for c in fwd + rev] == [None] * 4
    by_id = {c.candidate_id: c for c in rev}
    for c in fwd:
        o = by_id[c.candidate_id]
        g, h = c.geometry, o.geometry
        # Positions, length and direction are bit-identical in any candidate order.
        assert (g.p_a_ground_m, g.p_b_ground_m, g.length_m, g.unit_e) == (
            h.p_a_ground_m, h.p_b_ground_m, h.length_m, h.unit_e)
        # The transmission comes from finite differences through OpenSim's assembler, which
        # keeps internal state: entries for the coupled wrist coordinates move by ~2e-9 m/rad
        # between runs even from an identical state (see test_state_restored_and_order_independent).
        assert g.transmission_m_per_rad == pytest.approx(h.transmission_m_per_rad, abs=1e-8)
        assert (c.solution.force_N is None) == (o.solution.force_N is None)
        if c.solution.force_N is not None:  # the dip mount has no leverage on PIP_flex: no force
            assert c.solution.force_N == pytest.approx(o.solution.force_N, rel=1e-9)
        assert c.feasibility is o.feasibility and c.solution.reason is o.solution.reason


def test_a_failing_restore_does_not_mask_an_unexpected_error():
    from griplab.core.demand import compute_demand
    from griplab.pipeline import _evaluate_candidates

    class Broken(PlanarFinger):
        restores = 0

        def point_in_ground(self, body, local):
            if body == "Iphalanx1":
                raise RuntimeError("geometry blew up")
            return super().point_in_ground(body, local)

        def restore_state(self, state):
            Broken.restores += 1
            if Broken.restores > 1:  # the first restore (before the candidate) works
                raise GripLabError(Reason.ASSEMBLY_MISMATCH, "cannot restore")
            super().restore_state(state)

    case = analytic_case_with_poses([dict(ZERO)])
    backend = Broken()
    pose = case.poses[0]
    backend.set_pose(pose.values_rad)
    demand = compute_demand(backend, case.load, case.scope, case.tolerances)
    with pytest.raises(RuntimeError, match="geometry blew up") as e:
        _evaluate_candidates(case, backend, pose, demand)
    assert any("restoring" in n and "cannot restore" in n for n in e.value.__notes__)


def test_a_failing_restore_after_a_clean_pass_is_reported_not_swallowed():
    from griplab.core.demand import compute_demand
    from griplab.pipeline import _evaluate_candidates

    class Broken(PlanarFinger):
        restores = 0

        def restore_state(self, state):
            Broken.restores += 1
            if Broken.restores > 1:
                raise GripLabError(Reason.ASSEMBLY_MISMATCH, "cannot restore")
            super().restore_state(state)

    case = analytic_case_with_poses([dict(ZERO)])
    backend = Broken()
    backend.set_pose(case.poses[0].values_rad)
    demand = compute_demand(backend, case.load, case.scope, case.tolerances)
    with pytest.raises(GripLabError, match="cannot restore"):
        _evaluate_candidates(case, backend, case.poses[0], demand)


# ------------------------------------------------------------------ source labels and candidate errors


def test_residual_row_status_follows_the_residual_check():
    raw = raw_case()
    raw["candidates"][0]["allowed_direction"] = "push"  # the analytic case needs a pull
    run = run_pipeline(parse_case(raw), PlanarFinger())
    by = {r["output"]: r for r in rows_for(run) if r["candidate_id"]}
    row = by["residual_torque:PIP_flex"]
    assert row["value"] == pytest.approx(0.035)
    assert row["status"] == "fail" and row["reason"] == "residual_exceeds_tolerance"
    # the passing and unknown cases keep their statuses
    ok = run_pipeline(analytic_case_with_poses([dict(ZERO)]), PlanarFinger())
    row = {r["output"]: r for r in rows_for(ok) if r["candidate_id"]}["residual_torque:PIP_flex"]
    assert row["status"] == "ok" and row["reason"] == ""
    unk = run_pipeline(analytic_case_with_poses([dict(ZERO)], load=None), PlanarFinger())
    row = {r["output"]: r for r in rows_for(unk) if r["candidate_id"]}["residual_torque:PIP_flex"]
    assert row["status"] == "unassessed" and row["reason"] == "load_unknown"


def test_candidate_source_in_the_report_is_the_feasibility_source():
    from griplab.report import to_jsonable

    run = run_pipeline(analytic_case_with_poses([dict(ZERO)]), ComputedFinger())
    cand = to_jsonable(run.poses[0])["candidates"][0]
    assert cand["source"] == "synthetic_fixture"  # synthetic mount and synthetic hardware

    raw = raw_case()
    raw["candidates"][0]["source"] = "computed"
    run = run_pipeline(parse_case(raw), PlanarFinger())
    # the analytic backend keeps the mount synthetic whatever is declared
    assert _cand(run).source is Source.SYNTHETIC_FIXTURE


def test_computed_mount_is_weakened_only_by_synthetic_hardware():
    # isolates the hardware rule: the mount is computed, so only the hardware can weaken it
    def case(hw_source):
        raw = raw_case()
        raw["candidates"][0]["source"] = "computed"
        raw["hardware"]["source"] = hw_source
        return parse_case(raw)

    cr = _cand(run_pipeline(case("synthetic_test_only"), ComputedFinger()))
    assert cr.geometry.source is Source.COMPUTED
    assert cr.source is Source.SYNTHETIC_FIXTURE  # synthetic hardware weakens it
    cr = _cand(run_pipeline(case("vendor datasheet"), ComputedFinger()))
    assert cr.source is Source.COMPUTED  # non-synthetic hardware leaves it computed


def test_errored_candidate_source_is_the_weaker_of_the_declared_mount_and_the_backend():
    run = run_pipeline(_coincident_case(), PlanarFinger())
    cr = _cand(run)
    assert cr.error is not None and cr.source is Source.SYNTHETIC_FIXTURE
    raw = raw_case()
    raw["candidates"][0]["source"] = "computed"
    raw["hardware"]["source"] = "synthetic_test_only"
    # coincident endpoints: the candidate errors (COINCIDENT_ENDPOINTS) at its own pose
    make_endpoints_coincident(raw)
    # on the analytic (synthetic_fixture) backend a declared computed mount is not computed
    cr = _cand(run_pipeline(parse_case(raw), PlanarFinger()))
    assert cr.error is not None and cr.source is Source.SYNTHETIC_FIXTURE
    # on a computed backend it stays the declared mount, and the hardware does not weaken it
    cr = _cand(run_pipeline(parse_case(raw), ComputedFinger()))
    assert cr.error is not None and cr.source is Source.COMPUTED


def test_hardware_is_synthetic_ignores_case():
    from griplab.pipeline import hardware_is_synthetic

    raw = raw_case()
    hw = parse_case(raw).hardware
    for source, expected in (("Synthetic placeholder", True), ("SYNTHETIC_TEST_ONLY", True),
                             ("synthetic_test_only", True), ("vendor datasheet", False)):
        assert hardware_is_synthetic(
            parse_case({**raw, "hardware": {**raw["hardware"], "source": source}}).hardware
        ) is expected
    assert hardware_is_synthetic(None) is False and hw is not None


def _candidate_error_run():
    """A candidate declared ``computed`` on the analytic backend that errors at a pose that ran:
    coincident endpoints give no direction, so the geometry fails at the pose."""
    raw = make_endpoints_coincident(raw_case())
    raw["candidates"][0]["source"] = "computed"
    return run_pipeline(parse_case(raw), PlanarFinger())


def test_a_candidate_error_never_claims_more_than_the_backend_had():
    run = _candidate_error_run()
    (pose,) = run.poses
    assert pose.error is None  # the pose ran; only the candidate failed
    (cr,) = pose.candidates
    assert cr.error is Reason.COINCIDENT_ENDPOINTS and cr.geometry is None
    assert PlanarFinger().source is Source.SYNTHETIC_FIXTURE
    assert cr.source is Source.SYNTHETIC_FIXTURE  # not the declared computed
    assert "synthetic mount" in cr.verdict and "computed" not in cr.verdict
    assert run.summaries[0].source is Source.SYNTHETIC_FIXTURE
    (row,) = [r for r in per_pose_rows(run, "0" * 64) if r["output"] == "candidate"]
    assert row["status"] == "failed" and row["source"] == "synthetic_fixture"
