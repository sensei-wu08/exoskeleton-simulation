"""Report building and atomic result bundles (G0.7, G10.3, G10.5, G10.6).

Pure Python; no opensim.
"""
import csv
import json
import subprocess
import sys
from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path

import numpy as np
import pytest

from griplab.core.case import load_case
from griplab.core.demand import Demand
from griplab.core.states import (
    Check,
    Execution,
    Feasibility,
    GripLabError,
    Outcome,
    Reason,
    Source,
)
from griplab.reference import ReferenceRecord
from griplab.report import (
    REPORT_SCHEMA,
    build_report,
    input_sha256,
    to_jsonable,
    write_bundle,
)
from griplab.results import CandidateResult, PoseResult, RunResult

FIXTURE = Path(__file__).parent / "fixtures" / "analytic_case.json"
ENV = {"python": "3.12.0", "opensim": None}
MODEL = {"backend": "analytic", "sha256": None}
COORDS = ("MCP2_flex", "PIP_flex", "DIP_flex")

REQUIRED_KEYS = {
    "schema", "run_id", "started_utc", "finished_utc", "execution", "source", "hardware_source",
    "input_snapshot", "input_sha256", "load", "units", "coordinate_order", "model",
    "code_environment", "poses", "summaries", "comparison", "reference_comparison", "reference_uncompared",
    "physical_validation", "unmodelled_checks", "scope_exclusions", "logs", "partial", "n_failed_poses",
    "post_processing",
}


def make_demand() -> Demand:
    return Demand(
        force_frame="ground",
        coordinate_order=COORDS,
        holding_Nm=(0.08, 0.035, 0.01),
        target_coordinates=("PIP_flex",),
        assistance_Nm=(None, 0.035, None),
        contact_point_ground_m=(0.09, 0.0, 0.0),
        force_ground_N=(0.0, -1.0, 0.0),
        jacobian_m_per_rad=((0.0, 0.09, 0.0), (0.0, 0.045, 0.0), (0.0, 0.02, 0.0)),
        step_check=Check("step_check", Outcome.PASS),
        reason=None,
        assumptions={},
    )


def make_run(execution=Execution.COMPLETED, poses=None, with_ref=False) -> RunResult:
    case = load_case(FIXTURE)
    if poses is None:
        ref_check = None
        if with_ref:
            ref_check = Check("reference_regression", Outcome.PASS, 0.0, 1e-6, "N·m")
        poses = [
            PoseResult(
                pose_id="ref",
                requested_rad={"MCP2_flex": 0.0},
                actual_rad={"MCP2_flex": 0.0},
                demand=make_demand(),
                candidates=[CandidateResult("planar-1", "ref")],
                coupled=None,
                reference_check=ref_check,
                error=None,
                message=None,
            )
        ]
    return RunResult(
        case=case,
        source=Source.SYNTHETIC_FIXTURE,
        execution=execution,
        poses=poses,
        summaries=[],
        comparison=None,
        logs=["hello"],
    )


def failed_pose(pose_id="bad") -> PoseResult:
    return PoseResult(pose_id, {}, None, None, [], None, None, Reason.MISSING_FIELD, "missing DIP")


def report_for(run=None, **kw):
    return build_report(
        run or make_run(),
        run_id=kw.pop("run_id", "r1"),
        started_utc="2026-11-25T00:00:00Z",
        finished_utc="2026-11-25T00:00:01Z",
        model_identity=MODEL,
        environment=ENV,
        **kw,
    )


@pytest.fixture
def rep():
    return report_for()


# ---------------------------------------------------------------- hashing / jsonable


def test_input_hash_stable_and_key_order_independent():
    assert input_sha256({"b": 1, "a": [1.0, None]}) == input_sha256({"a": [1.0, None], "b": 1})


def test_input_hash_is_the_documented_formula():
    raw = {"b": 1, "a": [1.0, None], "u": "N·m"}
    text = json.dumps(
        raw, sort_keys=True, separators=(",", ":"), ensure_ascii=False, allow_nan=False
    )
    assert input_sha256(raw) == sha256(text.encode("utf-8")).hexdigest()


def test_input_hash_rejects_nan():
    with pytest.raises(ValueError):
        input_sha256({"x": float("nan")})


def test_nan_never_serialised():
    with pytest.raises(ValueError):
        to_jsonable({"x": float("nan")})


@pytest.mark.parametrize("bad", [float("inf"), float("-inf"), np.float64("nan"), np.float32("inf")])
def test_non_finite_anywhere_raises(bad):
    with pytest.raises(ValueError):
        to_jsonable({"a": [1, {"b": (bad,)}]})
    with pytest.raises(ValueError):
        to_jsonable(np.array([1.0, float(bad)]))


def test_negative_zero_normalised_everywhere():
    out = to_jsonable({"a": [-0.0, (-0.0,)], "b": np.float64(-0.0), "c": np.array([[-0.0, 1.0]])})
    text = json.dumps(out)
    assert "-0.0" not in text
    assert out == {"a": [0.0, [0.0]], "b": 0.0, "c": [[0.0, 1.0]]}


def test_to_jsonable_converts_types():
    @dataclass
    class D:
        s: Source
        t: tuple
        n: np.int64
        b: np.bool_

    out = to_jsonable(D(Source.REFERENCE, (1, 2), np.int64(3), np.bool_(True)))
    assert out == {"s": "reference", "t": [1, 2], "n": 3, "b": True}
    assert type(out["n"]) is int and out["b"] is True
    assert to_jsonable(None) is None
    assert to_jsonable({Reason.CANCELLED: 1}) == {"cancelled": 1}


def test_to_jsonable_rejects_unknown_type():
    with pytest.raises(TypeError):
        to_jsonable({"x": object()})


def test_report_modules_do_not_import_opensim():
    code = (
        "import sys, griplab.report, griplab.results; "
        "assert not any(m == 'opensim' or m.startswith(('opensim.', 'griplab.osim')) "
        "for m in sys.modules)"
    )
    r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


# ---------------------------------------------------------------- RunResult


def test_runresult_partial_derived_from_poses():
    ok = make_run().poses[0]
    run = make_run(poses=[ok, failed_pose()])
    assert run.partial is True and run.n_failed_poses == 1
    clean = make_run()
    assert clean.partial is False and clean.n_failed_poses == 0


# ---------------------------------------------------------------- build_report


def test_build_report_from_runresult(rep):
    assert REQUIRED_KEYS <= set(rep)
    assert "coupled" not in rep
    assert rep["schema"] == REPORT_SCHEMA == "griplab-report/0.2"
    assert rep["run_id"] == "r1"
    assert rep["execution"] == "completed"
    assert rep["source"] == "synthetic_fixture"
    assert rep["hardware_source"] == "synthetic_test_only"
    assert rep["physical_validation"] == "unassessed"
    assert rep["partial"] is False and rep["n_failed_poses"] == 0
    assert rep["model"] == MODEL and rep["code_environment"] == ENV
    assert rep["coordinate_order"] == list(COORDS)
    assert rep["logs"] == ["hello"]
    assert rep["poses"][0]["demand"]["holding_Nm"] == [0.08, 0.035, 0.01]
    assert rep["poses"][0]["candidates"][0]["feasibility"] == "unassessed"


def test_build_report_copies_partial_and_failed_count():
    run = make_run(poses=[make_run().poses[0], failed_pose()])
    r = report_for(run)
    assert r["partial"] is True and r["n_failed_poses"] == 1
    assert r["poses"][1]["error"] == "missing_field"


def test_report_is_strict_json_serialisable(rep):
    assert json.loads(json.dumps(rep, allow_nan=False)) == rep


def test_snapshot_and_hash(rep):
    run = make_run()
    assert rep["input_snapshot"] == run.case.raw
    assert rep["input_snapshot"] is not run.case.raw
    assert rep["input_sha256"] == input_sha256(run.case.raw)
    # the hash can be reproduced from the snapshot in the report itself
    assert rep["input_sha256"] == input_sha256(rep["input_snapshot"])


def test_hash_matches_snapshot_even_with_negative_zero():
    run = make_run()
    run.case.raw["poses"][0]["values"]["PIP_flex"] = -0.0
    r = report_for(run)
    assert r["input_sha256"] == input_sha256(r["input_snapshot"]) == input_sha256(run.case.raw)


def test_load_states_frame_explicitly(rep):
    assert rep["load"] == {
        "body": "Iphalanx3",
        "point_local_m": [0.01, 0.0, 0.0],
        "force_frame": "ground",
        "force_input_N": [0.0, -1.0, 0.0],
        "source": load_case(FIXTURE).load.source,
    }


def test_load_none_when_case_has_no_load():
    from dataclasses import replace

    run = make_run()
    run.case = replace(run.case, load=None)
    assert report_for(run)["load"] is None


def test_hardware_source_none_without_hardware():
    from dataclasses import replace

    run = make_run()
    run.case = replace(run.case, hardware=None)
    assert report_for(run)["hardware_source"] is None


def test_units_fixed(rep):
    assert rep["units"] == {
        "angle": "rad", "length": "m", "force": "N", "torque": "N·m", "transmission": "m/rad",
    }


def test_load_only_report_lists_unmodelled_checks():
    """The report's unmodelled list is the physical-review checks, even with no candidates."""
    from dataclasses import replace

    from griplab.core.feasibility import unmodelled_checks

    case = replace(load_case(FIXTURE), candidates=())
    pose = make_run().poses[0]
    pose.candidates = []  # a load-only run: no candidate results on any pose
    run = make_run(poses=[pose])
    run.case = case
    assert not run.case.candidates and not any(p.candidates for p in run.poses)
    rep = report_for(run)
    assert {c["name"] for c in rep["unmodelled_checks"]} == {c.name for c in unmodelled_checks()}
    assert all(c == {"name": c["name"], "outcome": "unassessed", "reason": "not_modelled"}
               for c in rep["unmodelled_checks"])
    assert [c["name"] for c in rep["scope_exclusions"]] == list(case.scope.exclusions)
    assert all(c == {"name": c["name"], "outcome": "unassessed", "reason": "not_modelled"}
               for c in rep["scope_exclusions"])


def test_report_load_block_carries_its_source(rep):
    case = load_case(FIXTURE)
    assert case.load.source and rep["load"]["source"] == case.load.source


def test_reference_comparison_none_without_reference_check(rep):
    assert rep["reference_comparison"] is None


def test_reference_uncompared_is_null_without_a_declared_reference(rep):
    # the key is always present; null means "no reference declared" (or one that was compared)
    assert "reference_uncompared" in rep and rep["reference_uncompared"] is None


def test_reference_uncompared_is_null_when_the_reference_was_compared():
    r = report_for(make_run(with_ref=True), reference=_record())
    assert r["reference_comparison"] is not None and r["reference_uncompared"] is None


def test_reference_uncompared_carries_the_reason_beside_the_null_comparison():
    run = make_run()
    run.reference_uncompared = "no pose matches the reference case exactly"
    r = report_for(run)
    assert r["reference_comparison"] is None
    assert r["reference_uncompared"] == "no pose matches the reference case exactly"
    # and it survives the bundle round trip as plain JSON
    assert json.loads(json.dumps(to_jsonable(r)))["reference_uncompared"] == run.reference_uncompared


def test_reference_comparison_with_check_and_record():
    record = _record()
    r = report_for(make_run(with_ref=True), reference=record)
    rc = r["reference_comparison"]
    assert rc["source"] == "reference"
    assert rc["record"]["case_id"] == "c" and rc["record"]["holding_Nm"] == [0.08, 0.035, 0.01]
    assert rc["check"]["name"] == "reference_regression" and rc["check"]["outcome"] == "pass"


def test_reference_check_without_record_raises():
    with pytest.raises(ValueError):
        report_for(make_run(with_ref=True))


def _record():
    return ReferenceRecord(
        case_id="c", source=Source.REFERENCE, coordinate_order=COORDS,
        holding_Nm=(0.08, 0.035, 0.01), contact_point_ground_m=(0.0, 0.0, 0.0),
        pose_deg={"MCP2_flex": 0.0}, load_body="Iphalanx3", load_point_local_m=(0.01, 0.0, 0.0),
        force_ground_N=(0.0, -1.0, 0.0), file_sha256="0" * 64, status="s",
    )


def _pose_with_check(pose_id, outcome):
    p = make_run().poses[0]
    p.pose_id = pose_id
    p.reference_check = Check(f"ref-{pose_id}", outcome)
    return p


def test_reference_comparison_prefers_first_non_pass_check():
    poses = [
        _pose_with_check("a", Outcome.PASS),
        _pose_with_check("b", Outcome.FAIL),
        _pose_with_check("c", Outcome.UNASSESSED),
    ]
    rc = report_for(make_run(poses=poses), reference=_record())["reference_comparison"]
    assert rc["check"]["name"] == "ref-b" and rc["check"]["outcome"] == "fail"


def test_reference_comparison_all_pass_uses_first():
    poses = [_pose_with_check("a", Outcome.PASS), _pose_with_check("b", Outcome.PASS)]
    rc = report_for(make_run(poses=poses), reference=_record())["reference_comparison"]
    assert rc["check"]["name"] == "ref-a"


def test_unknown_stays_null_not_zero():
    pose = PoseResult(
        "p", {"MCP2_flex": 0.0}, None, None, [], None, None, Reason.MISSING_FIELD, "m"
    )
    r = report_for(make_run(poses=[pose]))
    assert r["poses"][0]["actual_rad"] is None and r["poses"][0]["demand"] is None


# ---------------------------------------------------------------- CSV


def read_csv(path):
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def row(value, **kw):
    base = {
        "case_id": "c", "candidate_id": "k", "pose_id": "p", "output": "holding",
        "value": value, "unit": "N·m", "status": "ok", "reason": None, "source": "computed",
        "input_sha256": "ab",
    }
    base.update(kw)
    return base


def test_null_and_zero_distinct_in_csv(tmp_path, rep):
    rows = [
        row(None, status="unassessed", reason=Reason.NOT_TIMED, output="a"),
        row(0.0, output="b"),
        row(-0.0, output="c"),
        row(np.float64(-0.0), output="d"),
        row(0, output="e"),
        row(1.5, output="f"),
    ]
    p = write_bundle(rep, tmp_path, rows, [])
    got = read_csv(p / "per_pose.csv")
    assert [r["value"] for r in got] == ["", "0", "0", "0", "0", "1.5"]
    assert got[0]["status"] == "unassessed" and got[0]["reason"] == "not_timed"
    assert got[1]["reason"] == ""
    assert got[0]["unit"] == "N·m"
    header = (p / "per_pose.csv").read_text(encoding="utf-8").splitlines()[0]
    assert header == (
        "case_id,candidate_id,pose_id,output,value,unit,status,reason,source,input_sha256"
    )


def test_csv_non_finite_raises_and_leaves_nothing(tmp_path, rep):
    with pytest.raises(ValueError):
        write_bundle(rep, tmp_path, [row(float("nan"))], [])
    with pytest.raises(ValueError):
        write_bundle(rep, tmp_path, [row(float("inf"))], [])
    assert list(tmp_path.iterdir()) == []


@pytest.mark.parametrize(
    "kw",
    [
        {"status": "", "reason": Reason.NOT_TIMED},
        {"status": "unassessed", "reason": None},
        {"status": "unassessed", "reason": ""},
        {"status": None, "reason": Reason.NOT_TIMED},
    ],
)
def test_null_value_row_needs_status_and_reason(tmp_path, rep, kw):
    with pytest.raises(ValueError):
        write_bundle(rep, tmp_path, [row(None, **kw)], [])
    assert list(tmp_path.iterdir()) == []


def test_null_value_row_missing_status_key_rejected(tmp_path, rep):
    bad = row(None, reason=Reason.NOT_TIMED)
    del bad["status"]
    with pytest.raises(ValueError):
        write_bundle(rep, tmp_path, [bad], [])
    assert list(tmp_path.iterdir()) == []


def test_csv_unknown_column_rejected(tmp_path, rep):
    with pytest.raises(ValueError):
        write_bundle(rep, tmp_path, [dict(row(1.0), bogus=1)], [])
    assert list(tmp_path.iterdir()) == []


def test_series_csv_union_of_keys_first_seen_order(tmp_path, rep):
    series = [{"pose": "a", "x": 1.0}, {"pose": "b", "y": None, "x": -0.0}]
    p = write_bundle(rep, tmp_path, [], series)
    text = (p / "series.csv").read_text(encoding="utf-8").splitlines()
    assert text == ["pose,x,y", "a,1.0,", "b,0,"]


def test_empty_rows_make_header_only_and_empty_files(tmp_path, rep):
    p = write_bundle(rep, tmp_path, [], [])
    assert (p / "per_pose.csv").read_text(encoding="utf-8").splitlines() == [
        "case_id,candidate_id,pose_id,output,value,unit,status,reason,source,input_sha256"
    ]
    assert (p / "series.csv").read_bytes() == b""


# ---------------------------------------------------------------- write_bundle


def test_bundle_contents_and_report_json(tmp_path, rep):
    p = write_bundle(rep, tmp_path, [], [])
    assert p == tmp_path / "r1"
    names = sorted(x.name for x in p.iterdir())
    assert names == ["COMPLETE.json", "per_pose.csv", "report.json", "series.csv"]
    assert json.loads((p / "report.json").read_text(encoding="utf-8")) == rep
    assert not (tmp_path / ".tmp-r1").exists()


def test_complete_manifest_only_for_completed(tmp_path, rep):
    p = write_bundle(dict(rep, execution="failed"), tmp_path, [], [])
    assert not (p / "COMPLETE.json").exists()
    p2 = write_bundle(dict(rep, run_id="r2", execution="completed"), tmp_path, [], [])
    m = json.loads((p2 / "COMPLETE.json").read_text())
    assert m["files"]["report.json"] == sha256((p2 / "report.json").read_bytes()).hexdigest()
    assert set(m["files"]) == {"report.json", "per_pose.csv", "series.csv"}
    for name, digest in m["files"].items():
        assert digest == sha256((p2 / name).read_bytes()).hexdigest()
    assert m["run_id"] == "r2" and m["partial"] is False and m["n_failed_poses"] == 0


def test_manifest_carries_partial(tmp_path):
    run = make_run(poses=[make_run().poses[0], failed_pose()])
    p = write_bundle(report_for(run), tmp_path, [], [])
    m = json.loads((p / "COMPLETE.json").read_text())
    assert m["partial"] is True and m["n_failed_poses"] == 1


def test_existing_run_dir_untouched(tmp_path, rep):  # Review Focus 4
    p = write_bundle(rep, tmp_path, [], [])
    before = (p / "report.json").read_bytes()
    with pytest.raises(GripLabError) as e:
        write_bundle(rep, tmp_path, [], [])
    assert e.value.reason is Reason.OUTPUT_EXISTS and (p / "report.json").read_bytes() == before
    assert not (tmp_path / ".tmp-r1").exists()


def test_existing_non_bundle_dir_untouched(tmp_path, rep):
    (tmp_path / "r1").mkdir()
    (tmp_path / "r1" / "mine.txt").write_text("keep")
    with pytest.raises(GripLabError) as e:
        write_bundle(rep, tmp_path, [], [])
    assert e.value.reason is Reason.OUTPUT_EXISTS
    assert [x.name for x in (tmp_path / "r1").iterdir()] == ["mine.txt"]


def test_existing_tmp_dir_is_refused_and_untouched(tmp_path, rep):
    other = tmp_path / ".tmp-r1"
    other.mkdir()
    (other / "theirs.txt").write_text("owned by another process")
    with pytest.raises(GripLabError) as e:
        write_bundle(rep, tmp_path, [], [])
    assert e.value.reason is Reason.OUTPUT_EXISTS and e.value.field == "run_id"
    assert [x.name for x in other.iterdir()] == ["theirs.txt"]
    assert not (tmp_path / "r1").exists()


def test_failure_leaves_no_tmp_dir(tmp_path, rep, monkeypatch):
    import griplab.report as report_mod

    def boom(*a, **k):
        raise OSError("disk full")

    monkeypatch.setattr(report_mod.os, "replace", boom)
    with pytest.raises(OSError):
        write_bundle(rep, tmp_path, [], [])
    assert list(tmp_path.iterdir()) == []


def test_target_created_concurrently_is_output_exists_not_an_os_error(tmp_path, rep, monkeypatch):
    import griplab.report as report_mod

    def racing(src, dst):
        Path(dst).mkdir()
        (Path(dst) / "theirs.txt").write_text("another process")
        raise PermissionError("target appeared")

    monkeypatch.setattr(report_mod.os, "replace", racing)
    with pytest.raises(GripLabError) as e:
        write_bundle(rep, tmp_path, [], [])
    assert e.value.reason is Reason.OUTPUT_EXISTS and e.value.field == "run_id"
    assert isinstance(e.value.__cause__, PermissionError)
    assert [x.name for x in (tmp_path / "r1").iterdir()] == ["theirs.txt"]
    assert not (tmp_path / ".tmp-r1").exists()


def test_report_with_nan_fails_cleanly(tmp_path, rep):
    with pytest.raises(ValueError):
        write_bundle(dict(rep, bad=float("nan")), tmp_path, [], [])
    assert list(tmp_path.iterdir()) == []


def test_out_root_created(tmp_path, rep):
    p = write_bundle(rep, tmp_path / "a" / "b", [], [])
    assert (p / "report.json").is_file()


@pytest.mark.parametrize("bad", ["", ".", "..", "a/b", "a\\b", "../x"])
def test_unsafe_run_id_rejected(tmp_path, rep, bad):
    with pytest.raises(GripLabError) as e:
        write_bundle(dict(rep, run_id=bad), tmp_path, [], [])
    assert e.value.reason is Reason.INVALID_INPUT
    assert list(tmp_path.iterdir()) == []


def test_feasibility_enum_serialises():
    assert to_jsonable(Feasibility.INFEASIBLE) == "infeasible"
