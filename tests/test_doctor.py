"""`griplab doctor`: environment and model pre-flight. Runs without OpenSim."""

import hashlib
import json
import os
import subprocess
import sys
import types
from pathlib import Path

import pytest

from griplab import cli, doctor

REPO = Path(__file__).resolve().parent.parent
VERSIONS = {"python": "3.12.16", "numpy": "2.4.6", "scipy": "1.18.1", "opensim": "4.6"}


@pytest.fixture(autouse=True)
def isolated(monkeypatch):
    """No configured model, and OpenSim absent (a None entry makes the import raise ImportError)."""
    monkeypatch.delenv("GRIPLAB_MODEL", raising=False)
    monkeypatch.setitem(sys.modules, "opensim", None)
    monkeypatch.chdir(REPO)


def run(capsys, *argv):
    code = cli.main(["doctor", "--json", *argv])
    out = json.loads(capsys.readouterr().out)
    return code, out, {c["name"]: c for c in out["checks"]}


def lockfile(root: Path, **override):
    versions = VERSIONS | override
    (root / "env").mkdir()
    lines = [f"https://x.org/win-64/{name}-{version}-build_0.conda" for name, version in versions.items()]
    (root / "env/griplab-win-64.lock.txt").write_text("\n".join(["# c", "@EXPLICIT", *lines]), encoding="utf-8")


def test_ac_1_runs_without_opensim_or_model(capsys):
    code, out, checks = run(capsys)
    assert code == 0
    assert out["ok"] is True
    assert set(checks) == {"python", "numpy", "scipy", "pytest", "hypothesis", "opensim", "checkout", "model"}
    assert "missing" in checks["opensim"]["detail"]
    assert checks["opensim"]["status"] == "warn"
    assert checks["checkout"]["status"] == "pass"
    assert checks["model"]["status"] == "unassessed"


def test_ac_1_lockfile_match_drift_and_absent(capsys, monkeypatch, tmp_path):
    fake = types.ModuleType("opensim")
    fake.__version__ = "4.6"
    monkeypatch.setitem(sys.modules, "opensim", fake)
    monkeypatch.setattr(sys, "version_info", (3, 12, 16, "final", 0))
    monkeypatch.setattr("numpy.__version__", "2.4.6")
    monkeypatch.chdir(tmp_path)

    _, _, checks = run(capsys)
    assert {checks[n]["status"] for n in VERSIONS} == {"unassessed"}

    lockfile(tmp_path, scipy="0.0.1")
    code, _, checks = run(capsys)
    assert code == 0
    assert [checks[n]["status"] for n in ("python", "numpy", "opensim", "scipy")] == ["pass"] * 3 + ["warn"]
    assert checks["checkout"]["status"] == "warn"  # griplab is imported from REPO, not tmp_path


def test_ac_2_model_hash_match_mismatch_and_missing(capsys, monkeypatch, tmp_path):
    model = tmp_path / "m.osim"
    model.write_bytes(b"fake model")
    digest = hashlib.sha256(b"fake model").hexdigest()

    code, _, checks = run(capsys, "--model", str(model), "--expected-sha256", f"  {digest.upper()} ")
    assert (code, checks["model"]["status"]) == (0, "pass")

    monkeypatch.setenv("GRIPLAB_MODEL", str(model))
    code, out, checks = run(capsys)  # the env var, against the pinned Wrist_Model hash
    assert (code, out["ok"], checks["model"]["status"]) == (cli.EXIT_HASH, False, "fail")
    assert "b3d339730522d363d0d13272b7a134b37a987e8a5c5c1073bd03a82d1447f6aa" in checks["model"]["detail"]

    code, _, checks = run(capsys, "--model", str(tmp_path / "absent.osim"))
    assert (code, checks["model"]["status"]) == (cli.EXIT_FAILED, "fail")


@pytest.mark.parametrize("bad", ["", "abc", "z" * 64])
def test_ac_2_malformed_expected_sha256_is_invalid_input(capsys, bad):
    code, out, checks = run(capsys, "--expected-sha256", bad)
    assert (code, out["ok"], checks["expected_sha256"]["status"]) == (cli.EXIT_INPUT, False, "fail")


def test_ac_3_json_shape_and_text_output(capsys):
    _, out, _ = run(capsys)
    assert set(out) == {"ok", "checks", "scope_note"}
    assert "not a physical validation" in out["scope_note"]
    for check in out["checks"]:
        assert set(check) == {"name", "status", "detail"}
        assert check["status"] in {"pass", "warn", "fail", "unassessed"}

    assert cli.main(["doctor"]) == 0
    text = capsys.readouterr().out
    assert "[unassessed] model:" in text
    assert "not a physical validation" in text


def test_ac_4_no_opensim_flag_skips_the_import_and_writes_nothing(capsys, monkeypatch, tmp_path):
    imported = []
    real = doctor.importlib.import_module
    monkeypatch.setattr(doctor.importlib, "import_module", lambda name: imported.append(name) or real(name))
    monkeypatch.chdir(tmp_path)

    _, _, checks = run(capsys, "--no-opensim")

    assert "opensim" not in imported
    assert checks["opensim"]["status"] == "unassessed"
    assert list(tmp_path.iterdir()) == []


def test_ac_4_opensim_import_banner_does_not_reach_stdout(capsys, monkeypatch):
    def noisy(name):
        if name == "opensim":
            print("Found simbody-visualizer")
        raise ImportError(name)

    monkeypatch.setattr(doctor.importlib, "import_module", noisy)
    code, _, checks = run(capsys)  # run() fails to parse the JSON if the banner leaks
    assert code == cli.EXIT_FAILED  # numpy and scipy missing is a failure, never a pass
    assert checks["numpy"]["status"] == "fail"


def test_ac_5_reproduce_doc_mentions_doctor():
    assert "griplab doctor" in (REPO / "docs/reproduce.md").read_text(encoding="utf-8")


@pytest.mark.parametrize("blocked", ["numpy", "scipy"])
@pytest.mark.parametrize(
    "invoke",
    [
        "from griplab.cli import entry; sys.argv = ['griplab', 'doctor', '--no-opensim', '--json']; raise SystemExit(entry())",
        "from griplab.cli import main; raise SystemExit(main(['doctor', '--no-opensim', '--json']))",
    ],
)
def test_ac_1_fresh_process_diagnoses_missing_required_dependency(blocked, invoke):
    """Console-script and direct-import startup must not eagerly import numpy/scipy before doctor."""
    code = (
        "import sys\n"
        f"blocked = {blocked!r}\n"
        "class Blocker:\n"
        "    def find_spec(self, fullname, path=None, target=None):\n"
        "        if fullname == blocked or fullname.startswith(blocked + '.'):\n"
        "            raise ModuleNotFoundError(f'No module named {fullname!r}', name=fullname)\n"
        "sys.meta_path.insert(0, Blocker())\n"
        f"{invoke}\n"
    )
    env = {**os.environ, "PYTHONPATH": str(REPO / "src")}
    env.pop("GRIPLAB_MODEL", None)
    done = subprocess.run([sys.executable, "-c", code], cwd=REPO, env=env, capture_output=True, text=True, check=False)
    assert done.returncode == cli.EXIT_FAILED, done.stderr
    out = json.loads(done.stdout)
    checks = {c["name"]: c for c in out["checks"]}
    assert out["ok"] is False
    assert checks[blocked]["status"] == "fail"
    assert "missing" in checks[blocked]["detail"]
    assert checks["checkout"]["status"] == "pass"


@pytest.mark.parametrize(
    "exc",
    [OSError("broken DLL"), RuntimeError("init failed"), TypeError("bad abi"), SyntaxError("corrupt py")],
)
def test_ac_3_package_init_crash_becomes_fail_and_other_checks_still_run(capsys, monkeypatch, exc):
    real = doctor.importlib.import_module

    def flaky(name):
        if name == "scipy":
            raise exc
        return real(name)

    monkeypatch.setattr(doctor.importlib, "import_module", flaky)
    code, out, checks = run(capsys, "--no-opensim")
    assert code == cli.EXIT_FAILED
    assert out["ok"] is False
    assert checks["scipy"]["status"] == "fail"
    assert type(exc).__name__ in checks["scipy"]["detail"]
    assert str(exc) in checks["scipy"]["detail"]
    assert checks["checkout"]["status"] == "pass"
    assert checks["model"]["status"] == "unassessed"


def test_ac_2_explicit_empty_model_flag_is_invalid_input(capsys, monkeypatch, tmp_path):
    model = tmp_path / "m.osim"
    model.write_bytes(b"fake model")
    monkeypatch.setenv("GRIPLAB_MODEL", str(model))
    code, out, checks = run(capsys, "--model", "")
    assert (code, out["ok"], checks["model"]["status"]) == (cli.EXIT_INPUT, False, "fail")
