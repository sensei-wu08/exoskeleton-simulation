"""Pure helpers of griplab.osim.environment (ported from the old G1 smoke test). No OpenSim needed."""
import hashlib
import os
import subprocess
import sys

import pytest

from griplab.core.hashing import normalise_sha256
from griplab.osim import environment as env
from griplab.osim.environment import (
    EXPECTED_OPENSIM_VERSION,
    environment_identity,
    hash_status,
    is_zero_inertia,
    sha256_of_file,
    version_matches,
)

GOOD = "b3d339730522d363d0d13272b7a134b37a987e8a5c5c1073bd03a82d1447f6aa"


def test_expected_opensim_version():
    assert EXPECTED_OPENSIM_VERSION == "4.6"


# --- sha256 -------------------------------------------------------------------------------------
def test_file_hash(tmp_path):
    data = b"<OpenSimDocument/>\n" * 1000
    p = tmp_path / "m.osim"
    p.write_bytes(data)
    assert sha256_of_file(p) == hashlib.sha256(data).hexdigest()


def test_file_hash_reads_in_chunks(tmp_path):
    data = b"x" * (3 * (1 << 20) + 5)  # more than one read chunk
    p = tmp_path / "big.bin"
    p.write_bytes(data)
    assert sha256_of_file(p) == hashlib.sha256(data).hexdigest()


def test_normalise_accepts_upper_case_and_whitespace():
    assert normalise_sha256(" " + GOOD.upper() + "\n") == GOOD


def test_normalise_none_is_none():
    assert normalise_sha256(None) is None


@pytest.mark.parametrize("bad", ["", "abc", "g" * 64, GOOD + "0"])
def test_normalise_rejects_bad_values(bad):
    with pytest.raises(ValueError):
        normalise_sha256(bad)


def test_hash_status():
    assert hash_status(GOOD, GOOD) == "match"
    assert hash_status(GOOD, GOOD.upper()) == "match"
    assert hash_status("0" * 64, GOOD) == "mismatch"
    assert hash_status(GOOD, None) == "unchecked"


# --- version ------------------------------------------------------------------------------------
@pytest.mark.parametrize("actual", ["4.6", "4.6.1", "4.6-2026-03-31-d6972f9e6"])
def test_version_matches(actual):
    assert version_matches(actual, "4.6")


@pytest.mark.parametrize("actual", ["4.60", "4.5", "4", "None", "", "14.6", "4.6x"])
def test_version_does_not_match(actual):
    assert not version_matches(actual, "4.6")


# --- inertia ------------------------------------------------------------------------------------
def test_zero_inertia():
    assert is_zero_inertia([0.0] * 6)


def test_nonzero_inertia():
    assert not is_zero_inertia([0, 0, 1e-12, 0, 0, 0])


def test_inertia_tolerance():
    assert is_zero_inertia([1e-12] * 6, tol=1e-9)


def test_inertia_wrong_length():
    with pytest.raises(ValueError):
        is_zero_inertia([0.0] * 3)


# --- environment identity -----------------------------------------------------------------------
KEYS = {"python", "platform", "opensim", "numpy", "scipy", "griplab", "git_commit", "git_dirty"}


def test_identity_has_all_keys_and_known_values():
    ident = environment_identity()
    assert set(ident) == KEYS
    import griplab

    assert ident["griplab"] == griplab.__version__
    assert ident["python"] == sys.version.split()[0]
    assert ident["numpy"] and ident["scipy"] and ident["platform"]


def test_identity_has_no_prefix_path():
    for value in environment_identity().values():
        assert (os.sep + "envs" + os.sep) not in str(value)


def test_identity_git_fields_describe_this_repo():
    ident = environment_identity()
    if ident["git_commit"] is None:
        pytest.skip("git or the .git directory is unavailable here")
    assert len(ident["git_commit"]) == 40
    assert isinstance(ident["git_dirty"], bool)


def test_identity_without_git_is_none_not_error(monkeypatch):
    def boom(*a, **k):
        raise FileNotFoundError("git")

    monkeypatch.setattr(env.subprocess, "run", boom)
    ident = environment_identity()
    assert ident["git_commit"] is None and ident["git_dirty"] is None
    assert ident["python"]  # the rest is still filled


def test_identity_git_failure_exit_is_none(monkeypatch):
    def fail(cmd, **k):
        return subprocess.CompletedProcess(cmd, 128, stdout="", stderr="fatal: not a git repository")

    monkeypatch.setattr(env.subprocess, "run", fail)
    ident = environment_identity()
    assert ident["git_commit"] is None and ident["git_dirty"] is None


def test_identity_without_opensim_is_none(monkeypatch):
    monkeypatch.setitem(sys.modules, "opensim", None)  # makes `import opensim` raise ImportError
    assert environment_identity()["opensim"] is None


def test_identity_never_raises_when_everything_fails(monkeypatch):
    for name in ("opensim", "numpy", "scipy"):
        monkeypatch.setitem(sys.modules, name, None)

    def boom(*a, **k):
        raise OSError("no")

    monkeypatch.setattr(env.subprocess, "run", boom)
    ident = environment_identity()
    assert set(ident) == KEYS
    assert ident["opensim"] is None and ident["numpy"] is None and ident["scipy"] is None
    assert ident["git_commit"] is None and ident["git_dirty"] is None


@pytest.mark.opensim
def test_identity_reports_opensim_version():
    ident = environment_identity()
    assert ident["opensim"] and version_matches(ident["opensim"], EXPECTED_OPENSIM_VERSION)
