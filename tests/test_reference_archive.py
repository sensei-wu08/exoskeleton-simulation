import json
from hashlib import sha256

from griplab import REPO_ROOT

REF = REPO_ROOT / "reference" / "first-case"


def test_reference_files_match_manifest_hashes():
    manifest = json.loads((REF / "wrist-model-manifest.json").read_text())
    expected = {a["filename"]: a["sha256"] for a in manifest["artifacts"]}
    for name in ["first_case_results.json", "first_case_torques.csv", "wrist_first_case_gui_v2.py"]:
        assert sha256((REF / name).read_bytes()).hexdigest() == expected[name]


def test_opensim_marker_registered(pytestconfig):
    assert any(m.startswith("opensim") for m in pytestconfig.getini("markers"))
