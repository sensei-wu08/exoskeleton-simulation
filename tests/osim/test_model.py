"""griplab.osim.model: classified loading, geometry listing, and the lazy-import guarantee."""
import hashlib
import os
import subprocess
import sys
import textwrap

import pytest

from griplab.core.states import GripLabError, Reason
from griplab.osim.model import LoadedModel, load_model, missing_geometry

WRIST_SHA = "b3d339730522d363d0d13272b7a134b37a987e8a5c5c1073bd03a82d1447f6aa"


def test_missing_model_is_classified(tmp_path):
    with pytest.raises(GripLabError) as e:
        load_model(tmp_path / "nope.osim", None)
    assert e.value.reason is Reason.MODEL_NOT_FOUND


def test_hash_mismatch_blocks_by_default(tmp_path):
    p = tmp_path / "dummy.osim"
    p.write_bytes(b"dummy bytes")
    actual = hashlib.sha256(b"dummy bytes").hexdigest()
    other = hashlib.sha256(b"other bytes").hexdigest()
    with pytest.raises(GripLabError) as e:
        load_model(p, other)
    assert e.value.reason is Reason.MODEL_HASH_MISMATCH
    assert actual in e.value.message and other in e.value.message
    # the file is still untouched and no sibling was written
    assert p.read_bytes() == b"dummy bytes" and [x.name for x in tmp_path.iterdir()] == ["dummy.osim"]


def test_unreadable_model_file_is_classified(tmp_path, monkeypatch):
    p = tmp_path / "locked.osim"
    p.write_bytes(b"x")

    def deny(path):
        raise PermissionError(13, "Permission denied")

    monkeypatch.setattr("griplab.osim.model.sha256_of_file", deny)
    with pytest.raises(GripLabError) as e:
        load_model(p, None)
    assert e.value.reason is Reason.MODEL_NOT_FOUND
    assert "cannot read model file" in e.value.message and "Permission denied" in e.value.message


def test_invalid_expected_hash_is_invalid_input(tmp_path):
    p = tmp_path / "dummy.osim"
    p.write_bytes(b"x")
    with pytest.raises(GripLabError) as e:
        load_model(p, "not-a-hash")
    assert e.value.reason is Reason.INVALID_INPUT and e.value.field == "model.sha256"


def test_missing_geometry_listed_from_xml(tmp_path):
    p = tmp_path / "m.osim"
    p.write_text(
        "<OpenSimDocument><Model><Body><attached_geometry><Mesh>"
        "<mesh_file>a.vtp</mesh_file></Mesh><Mesh><mesh_file>b.vtp</mesh_file></Mesh>"
        "</attached_geometry></Body></Model></OpenSimDocument>"
    )
    (tmp_path / "a.vtp").write_text("x")
    assert missing_geometry(p, []) == ["b.vtp"]


def test_missing_geometry_searches_geometry_subdir_and_extra_dirs(tmp_path):
    p = tmp_path / "m.osim"
    p.write_text(
        "<R><mesh_file>a.vtp</mesh_file><mesh_file>b.vtp</mesh_file>"
        "<mesh_file>c.vtp</mesh_file><mesh_file>a.vtp</mesh_file></R>"
    )
    (tmp_path / "Geometry").mkdir()
    (tmp_path / "Geometry" / "a.vtp").write_text("x")
    extra = tmp_path / "extra"
    extra.mkdir()
    (extra / "b.vtp").write_text("x")
    assert missing_geometry(p, [extra]) == ["c.vtp"]
    assert missing_geometry(p, []) == ["b.vtp", "c.vtp"]  # deduplicated, file order


def test_missing_geometry_ignores_blank_entries(tmp_path):
    p = tmp_path / "m.osim"
    p.write_text("<R><mesh_file>  </mesh_file><mesh_file/></R>")
    assert missing_geometry(p, []) == []


def test_loaded_model_fields():
    assert list(LoadedModel.__dataclass_fields__) == [
        "model", "state", "path", "sha256", "expected_sha256", "hash_status",
        "opensim_version", "warnings",
    ]


# --- opensim must stay a lazy import ------------------------------------------------------------
LAZY_SCRIPT = textwrap.dedent(
    """
    import sys
    import griplab.osim.environment as environment
    import griplab.osim.model as model
    import griplab.osim.audit as audit
    import griplab.osim.backend as backend_mod
    assert audit.suitability([], [])["dynamics"].startswith("unsupported")
    assert "opensim" not in sys.modules, "opensim was imported at module import time"

    from pathlib import Path
    import tempfile
    from griplab.core.states import GripLabError, Reason

    tmp = Path(tempfile.mkdtemp())
    p = tmp / "m.osim"
    p.write_text("<R><mesh_file>a.vtp</mesh_file></R>")
    assert environment.sha256_of_file(p)
    assert environment.version_matches("4.6-x", "4.6")
    assert model.missing_geometry(p, []) == ["a.vtp"]
    ident = environment.environment_identity()
    assert ident["opensim"] is None, ident
    try:
        model.load_model(tmp / "nope.osim", None)
    except GripLabError as e:
        assert e.reason is Reason.MODEL_NOT_FOUND
    else:
        raise AssertionError("expected MODEL_NOT_FOUND")
    try:
        model.load_model(p, None)
    except GripLabError as e:
        assert e.reason is Reason.OPENSIM_VERSION_MISMATCH, e.reason
        assert "opensim" in e.message
    else:
        raise AssertionError("expected an OpenSim import failure to be classified")
    print("LAZY_OK")
    """
)


def test_modules_import_and_non_opensim_functions_work_without_opensim(tmp_path):
    stub_dir = tmp_path / "stub"
    stub_dir.mkdir()
    (stub_dir / "opensim.py").write_text('raise ImportError("opensim stub: deliberately unavailable")\n')
    work = tmp_path / "work"
    work.mkdir()
    pypath = os.pathsep.join(p for p in [str(stub_dir), os.environ.get("PYTHONPATH", "")] if p)
    child_env = {**os.environ, "PYTHONPATH": pypath}
    r = subprocess.run([sys.executable, "-c", LAZY_SCRIPT], cwd=work, env=child_env,
                       capture_output=True, text=True)
    assert r.returncode == 0 and "LAZY_OK" in r.stdout, r.stdout + r.stderr


# --- real OpenSim -------------------------------------------------------------------------------
@pytest.mark.opensim
def test_real_model_loads_and_source_unchanged(model_path):
    before = (model_path.read_bytes(), model_path.stat().st_mtime_ns)
    lm = load_model(model_path, WRIST_SHA)
    assert lm.hash_status == "match" and lm.model.getName() == "Wrist_Model"
    assert lm.model.getBodySet().getSize() == 28 and lm.model.getCoordinateSet().getSize() == 14
    assert (model_path.read_bytes(), model_path.stat().st_mtime_ns) == before
    assert lm.sha256 == WRIST_SHA and lm.expected_sha256 == WRIST_SHA
    assert lm.path == model_path and lm.opensim_version.startswith("4.6")
    assert isinstance(lm.warnings, tuple)
    assert lm.state.getNQ() > 0  # the state returned by initSystem()


@pytest.mark.opensim
def test_real_model_siblings_not_written(model_path):
    names = sorted(x.name for x in model_path.parent.iterdir())
    load_model(model_path, WRIST_SHA)
    assert sorted(x.name for x in model_path.parent.iterdir()) == names


@pytest.mark.opensim
def test_real_model_unchecked_when_no_expected_hash(model_path):
    lm = load_model(model_path, None)
    assert lm.hash_status == "unchecked" and lm.expected_sha256 is None
    assert not any(w.startswith("model_hash_mismatch") for w in lm.warnings)


@pytest.mark.opensim
def test_real_model_hash_mismatch_allowed_warns(model_path):
    other = "0" * 64
    lm = load_model(model_path, other, allow_hash_mismatch=True)
    assert lm.hash_status == "mismatch" and lm.expected_sha256 == other
    assert f"model_hash_mismatch:{lm.sha256}" in lm.warnings
    assert lm.model.getName() == "Wrist_Model"


@pytest.mark.opensim
def test_real_model_hash_mismatch_blocks_before_loading(model_path):
    with pytest.raises(GripLabError) as e:
        load_model(model_path, "0" * 64)
    assert e.value.reason is Reason.MODEL_HASH_MISMATCH


@pytest.mark.opensim
def test_real_model_missing_geometry_becomes_warnings_not_error(model_path):
    lm = load_model(model_path, WRIST_SHA)
    expected = missing_geometry(model_path, [])
    assert [w for w in lm.warnings if w.startswith("missing_geometry:")] == [
        f"missing_geometry:{n}" for n in expected
    ]


@pytest.mark.opensim
def test_garbage_file_is_parse_error(tmp_path):
    p = tmp_path / "garbage.osim"
    p.write_text("not xml")
    with pytest.raises(GripLabError) as e:
        load_model(p, None)
    assert e.value.reason is Reason.MODEL_PARSE_ERROR and e.value.message


@pytest.mark.opensim
def test_wrong_opensim_version_is_classified(model_path, monkeypatch):
    import opensim

    monkeypatch.setattr(opensim, "GetVersion", lambda: "4.5-fake")
    with pytest.raises(GripLabError) as e:
        load_model(model_path, None)
    assert e.value.reason is Reason.OPENSIM_VERSION_MISMATCH and "4.5-fake" in e.value.message


LOG_SCRIPT = textwrap.dedent(
    """
    import sys
    from pathlib import Path
    from griplab.osim.model import load_model
    load_model(Path(sys.argv[1]), None)
    print("LOADED")
    """
)


@pytest.mark.opensim
def test_load_writes_no_opensim_log_into_cwd(model_path, tmp_path):
    # A fresh process, so an earlier in-process OpenSim use cannot hide the log sink.
    work = tmp_path / "work"
    work.mkdir()
    r = subprocess.run([sys.executable, "-c", LOG_SCRIPT, str(model_path)], cwd=work,
                       capture_output=True, text=True)
    assert r.returncode == 0 and "LOADED" in r.stdout, r.stdout + r.stderr
    assert list(work.iterdir()) == []


@pytest.mark.opensim
def test_unreadable_version_is_classified(model_path, monkeypatch):
    import opensim

    def boom():
        raise RuntimeError("no version")

    monkeypatch.setattr(opensim, "GetVersion", boom)
    with pytest.raises(GripLabError) as e:
        load_model(model_path, None)
    assert e.value.reason is Reason.OPENSIM_VERSION_MISMATCH and "no version" in e.value.message
