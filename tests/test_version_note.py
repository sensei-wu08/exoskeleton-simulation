"""The CI version-note script (.github/scripts/version_note.py): lockfile parsing and the note text."""
import importlib.util
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("version_note", REPO / ".github" / "scripts" / "version_note.py")
vn = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(vn)

SAMPLE = (
    "# platform: win-64\r\n@EXPLICIT\r\n"
    "https://conda.anaconda.org/conda-forge/noarch/python_abi-3.12-9_cp312.conda\r\n"
    "https://conda.anaconda.org/conda-forge/win-64/python-3.12.16-hb12b558_0_cpython.conda\r\n"
    "https://conda.anaconda.org/conda-forge/win-64/numpy-2.4.6-py312ha3f287d_0.conda\r\n"
    "https://conda.anaconda.org/opensim-org/win-64/opensim-4.6-py312np24.conda\r\n"
    "https://conda.anaconda.org/conda-forge/win-64/scipy-1.18.1-py312hbeecc1a_4.conda\r\n"
    "https://conda.anaconda.org/conda-forge/win-64/libpython-3.12.16-hfb4101e_0_cpython.conda\r\n"
)
SAME = {"python": "3.12.16", "numpy": "2.4.6", "scipy": "1.18.1"}


def test_parse_lock_reads_versions_and_ignores_lookalike_names():
    assert vn.parse_lock(SAMPLE) == {"python": "3.12.16", "numpy": "2.4.6", "scipy": "1.18.1", "opensim": "4.6"}


def test_parse_lock_refuses_a_lockfile_missing_a_package():
    with pytest.raises(vn.LockfileError, match="scipy"):
        vn.parse_lock(SAMPLE.replace("scipy-1.18.1", "scipy_extra-1.18.1"))
    with pytest.raises(vn.LockfileError):
        vn.parse_lock("not a lockfile\n")


def test_the_real_lockfile_parses():
    got = vn.parse_lock((REPO / "env" / "griplab-win-64.lock.txt").read_text(encoding="utf-8"))
    assert {"python", "numpy", "scipy"} <= set(got)


def test_note_names_the_difference_and_the_opensim_pin():
    lines, summary = vn.build_note(vn.parse_lock(SAMPLE), {**SAME, "numpy": "2.5.5"})
    assert lines == [
        "NOTE: CI numpy 2.5.5 differs from the local lockfile numpy 2.4.6 "
        "(OpenSim 4.6 pins numpy 2.4.*). Tests tolerate build noise up to 1e-9."
    ]
    assert "| numpy | 2.5.5 | 2.4.6 | differs |" in summary and "| scipy | 1.18.1 | 1.18.1 | same |" in summary


def test_note_when_everything_matches():
    lines, _ = vn.build_note(vn.parse_lock(SAMPLE), SAME)
    assert len(lines) == 1 and lines[0].startswith("OK:")


def test_a_difference_never_fails_but_a_bad_lockfile_does(tmp_path, monkeypatch, capsys):
    good = tmp_path / "lock.txt"
    good.write_text(SAMPLE, encoding="utf-8")
    summary = tmp_path / "summary.md"
    monkeypatch.setenv("GITHUB_STEP_SUMMARY", str(summary))
    monkeypatch.setattr(vn, "installed_versions", lambda: {**SAME, "numpy": "9.9.9"})
    assert vn.main(["version_note.py", str(good)]) == 0
    assert "numpy 9.9.9 differs" in capsys.readouterr().out
    assert "| numpy | 9.9.9 | 2.4.6 | differs |" in summary.read_text(encoding="utf-8")
    bad = tmp_path / "bad.txt"
    bad.write_text("nothing here\n", encoding="utf-8")
    assert vn.main(["version_note.py", str(bad)]) == 1
    assert vn.main(["version_note.py", str(tmp_path / "missing.txt")]) == 1
