"""The shared pytest setup in tests/conftest.py and pyproject.toml."""


def test_opensim_marker_registered(pytestconfig):
    assert any(m.startswith("opensim") for m in pytestconfig.getini("markers"))
