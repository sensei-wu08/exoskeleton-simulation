"""`griplab validate`: check a case file with no model, no OpenSim and no writes."""
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

from fixtures.helpers import set_dotted
from griplab import cli

REPO = Path(__file__).resolve().parent.parent
FIXTURE = REPO / "tests" / "fixtures" / "analytic_case.json"
SHIPPED = sorted((REPO / "cases").glob("*.json"))
SWEEP = {"base": "ref", "mode": "independent_grid",
         "vary": {"PIP_flex": {"start": 0, "stop": 10, "step": 5, "unit": "deg"}}}


def write_case(tmp_path: Path, **overrides) -> Path:
    raw = json.loads(FIXTURE.read_text(encoding="utf-8"))
    set_dotted(raw, overrides)
    path = tmp_path / "case.json"
    path.write_text(json.dumps(raw), encoding="utf-8")
    return path


def test_ac_1_valid_case_prints_summary_and_scope_note(capsys):
    assert cli.main(["validate", str(FIXTURE)]) == 0
    out, err = capsys.readouterr()
    head, note = out.splitlines()
    assert head == "VALID: analytic-planar-001 (single, 1 pose(s), 1 candidate(s))"
    assert "not checked without a model" in note
    assert err == ""


def test_ac_1_pose_range_is_counted_after_expansion(tmp_path, capsys):
    case = write_case(tmp_path, pose_range=SWEEP)
    assert cli.main(["validate", str(case)]) == 0
    assert "4 pose(s)" in capsys.readouterr().out  # the explicit pose plus 0, 5 and 10 deg


def test_ac_2_json_output_for_valid_case(capsys):
    assert cli.main(["validate", str(FIXTURE), "--json"]) == 0
    data = json.loads(capsys.readouterr().out)
    note = data.pop("scope_note")
    assert "not checked without a model" in note
    assert data == {
        "valid": True, "case_id": "analytic-planar-001", "schema_version": "griplab-case/0.1",
        "solver": "single", "n_poses": 1, "n_candidates": 1,
        "has_load": True, "has_pose_range": False,
    }


def test_ac_2_json_flags_follow_the_case(tmp_path, capsys):
    case = write_case(tmp_path, load=None, pose_range=SWEEP)
    assert cli.main(["validate", str(case), "--json"]) == 0
    data = json.loads(capsys.readouterr().out)
    assert (data["has_load"], data["has_pose_range"], data["n_poses"]) == (False, True, 4)


BAD = {
    "unknown_key": ({"surprise": 1}, "invalid_input"),
    "bad_unit": ({"load.force_unit": "lbf"}, "unit_unknown"),
    "same_body": ({"candidates": [{
        "id": "c", "a": {"body": "Iphalanx1", "point_local": [0, 0, 0], "unit": "m"},
        "b": {"body": "Iphalanx1", "point_local": [0.01, 0, 0], "unit": "m"},
        "allowed_direction": "both", "source": "synthetic_fixture"}]}, "same_body"),
    "bad_pose_range": ({"pose_range": {**SWEEP, "base": "nope"}}, "invalid_input"),
}


def bad_case(tmp_path: Path, kind: str) -> tuple[Path, str]:
    if kind == "missing_file":
        return tmp_path / "absent.json", "invalid_input"
    if kind == "invalid_json":
        path = tmp_path / "broken.json"
        path.write_text("{", encoding="utf-8")
        return path, "invalid_input"
    overrides, reason = BAD[kind]
    return write_case(tmp_path, **overrides), reason


KINDS = ["missing_file", "invalid_json", *BAD]


@pytest.mark.parametrize("kind", KINDS)
def test_ac_3_invalid_case_text_mode(tmp_path, capsys, kind):
    path, reason = bad_case(tmp_path, kind)
    assert cli.main(["validate", str(path)]) == cli.EXIT_INPUT
    out, err = capsys.readouterr()
    assert out == ""
    assert err.startswith(f"error: {reason}: ")


@pytest.mark.parametrize("kind", KINDS)
def test_ac_3_invalid_case_json_mode(tmp_path, capsys, kind):
    path, reason = bad_case(tmp_path, kind)
    assert cli.main(["validate", str(path), "--json"]) == cli.EXIT_INPUT
    out, err = capsys.readouterr()
    data = json.loads(out)
    assert err == ""
    assert set(data) == {"valid", "reason", "message", "field"}
    assert data["valid"] is False
    assert data["reason"] == reason
    assert data["message"]
    assert data["field"] is None or isinstance(data["field"], str)


def test_ac_3_json_names_the_offending_field(tmp_path, capsys):
    path, _ = bad_case(tmp_path, "bad_unit")
    cli.main(["validate", str(path), "--json"])
    assert json.loads(capsys.readouterr().out)["field"] == "load.force_unit"


@pytest.mark.parametrize("case", [*SHIPPED, FIXTURE], ids=lambda p: p.name)
def test_ac_4_shipped_cases_are_valid(case):
    assert cli.main(["validate", str(case)]) == 0


def test_ac_4_all_five_shipped_cases_are_covered():
    assert len(SHIPPED) == 5


def test_ac_4_subprocess_imports_no_opensim_and_writes_nothing(tmp_path):
    env = {**os.environ, "PYTHONPATH": str(REPO / "src"), "PYTHONDONTWRITEBYTECODE": "1"}
    done = subprocess.run(
        [sys.executable, "-X", "importtime", "-m", "griplab.cli", "validate", str(FIXTURE)],
        cwd=tmp_path, env=env, capture_output=True, text=True, encoding="utf-8", check=False,
    )
    assert done.returncode == 0, done.stderr
    imported = [line.rsplit("|", 1)[-1].strip()
                for line in done.stderr.splitlines() if line.startswith("import time:")]
    assert "griplab.core.case" in imported
    assert not [m for m in imported if m.split(".")[0] == "opensim" or m.startswith("griplab.osim")]
    assert list(tmp_path.iterdir()) == []


@pytest.mark.parametrize("doc", ["README.md", "docs/user-guide.md"])
def test_ac_5_docs_describe_validate(doc):
    assert "griplab validate <case.json> [--json]" in (REPO / doc).read_text(encoding="utf-8")
