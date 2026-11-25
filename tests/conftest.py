"""Shared pytest setup: the `opensim` marker gate and the `model_path` fixture.

Every test marked `@pytest.mark.opensim`, or using the `model_path` fixture, is
skipped when `import opensim` fails or GRIPLAB_MODEL is unset / not a file. Under
`--require-opensim` the same condition fails the test instead, so a skip can never
pass as "verified on the real model".
"""
import os
from pathlib import Path

import pytest


def pytest_addoption(parser):
    parser.addoption(
        "--require-opensim",
        action="store_true",
        default=False,
        help="fail (instead of skip) opensim-marked tests when opensim or GRIPLAB_MODEL is missing",
    )


def _opensim_problem() -> str | None:
    """Return why OpenSim tests cannot run, or None when they can."""
    try:
        import opensim  # noqa: F401
    except Exception as exc:  # ImportError, or a broken native install
        return f"opensim is not importable ({type(exc).__name__}: {exc})"
    raw = os.environ.get("GRIPLAB_MODEL")
    if not raw:
        return "GRIPLAB_MODEL is not set"
    if not Path(raw).is_file():
        return f"GRIPLAB_MODEL does not point to a file: {raw}"
    return None


_REQUIRE_FAIL = pytest.StashKey[str]()


def pytest_collection_modifyitems(config, items):
    problem = None
    for item in items:
        # A test that asks for `model_path` needs the model whether or not it is marked.
        uses_model = "model_path" in getattr(item, "fixturenames", ())
        if item.get_closest_marker("opensim") is None and not uses_model:
            continue
        if problem is None:
            problem = _opensim_problem() or ""
        if not problem:
            continue
        if config.getoption("--require-opensim"):
            # Skipping is not allowed here: the test body is replaced by a failure.
            item.stash[_REQUIRE_FAIL] = problem
            item.runtest = _make_failer(problem)
        else:
            item.add_marker(pytest.mark.skip(reason=problem))


def _make_failer(problem):
    def _fail():
        pytest.fail(f"--require-opensim: {problem}", pytrace=False)

    return _fail


@pytest.fixture
def model_path(request) -> Path:
    """Path of the Wrist_Model from GRIPLAB_MODEL; skip (or fail under --require-opensim) if unavailable."""
    problem = _opensim_problem()
    if problem and request.node.stash.get(_REQUIRE_FAIL, None):
        # Gated test under --require-opensim: its body is already replaced by a failure.
        return Path(os.environ.get("GRIPLAB_MODEL", ""))
    if problem:
        if request.config.getoption("--require-opensim"):
            pytest.fail(f"--require-opensim: {problem}", pytrace=False)
        pytest.skip(problem)
    return Path(os.environ["GRIPLAB_MODEL"])


@pytest.fixture(scope="session")
def lm(request):
    """The Wrist_Model loaded once per session (no hash pin); skip, or fail under --require-opensim, if unavailable.

    Treat it as read-only: a test that changes the model must load its own copy.
    """
    problem = _opensim_problem()
    if problem:
        if request.config.getoption("--require-opensim"):
            pytest.fail(f"--require-opensim: {problem}", pytrace=False)
        pytest.skip(problem)
    from griplab.osim.model import load_model

    return load_model(Path(os.environ["GRIPLAB_MODEL"]), None)
