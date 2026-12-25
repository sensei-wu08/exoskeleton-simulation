"""The shared pytest setup in tests/conftest.py and pyproject.toml."""
import pytest


def test_opensim_marker_registered(pytestconfig):
    assert any(m.startswith("opensim") for m in pytestconfig.getini("markers"))


def test_hypothesis_profiles_are_registered():
    hypothesis = pytest.importorskip("hypothesis")
    profiles = {name: hypothesis.settings.get_profile(name) for name in ("local", "ci", "ci-heavy")}
    assert {name: p.max_examples for name, p in profiles.items()} == {"local": 50, "ci": 100, "ci-heavy": 500}
    assert all(p.deadline is None for p in profiles.values())
    assert profiles["ci"].derandomize  # a pull request never fails on a random draw
    assert not profiles["local"].derandomize  # a local run looks for new cases, even with CI set
    assert not profiles["ci-heavy"].derandomize  # the heavy run looks for new cases
    assert profiles["ci"].database is None
    assert profiles["ci-heavy"].database is None
    assert profiles["local"].database is not None
