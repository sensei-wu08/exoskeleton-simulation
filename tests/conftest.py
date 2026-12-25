"""Shared pytest setup: the `opensim` marker gate and the shared fixtures.

Every test marked `@pytest.mark.opensim`, or using a model fixture (`model_path`, `lm`,
`backend`, directly or through another fixture), is skipped when `import opensim` fails or
GRIPLAB_MODEL is unset / not a file. Under `--require-opensim` the same condition fails the
test instead, so a skip can never pass as "verified on the real model".
"""
import os
from pathlib import Path

import pytest

try:
    from hypothesis import settings
    from hypothesis.database import DirectoryBasedExampleDatabase
except ImportError:  # optional: only the property tests need it, and they skip without it
    settings = None

if settings is not None:
    # derandomize is always explicit: on a CI machine Hypothesis turns it on by default, and only the
    # "ci" profile is meant to repeat the same cases.
    settings.register_profile(
        "local",
        max_examples=50,
        deadline=None,
        derandomize=False,
        database=DirectoryBasedExampleDatabase(".hypothesis_db"),
    )
    settings.register_profile(
        "ci", max_examples=100, deadline=None, derandomize=True, database=None, print_blob=True
    )
    settings.register_profile(
        "ci-heavy", max_examples=500, deadline=None, derandomize=False, database=None, print_blob=True
    )
    # --hypothesis-profile=<name> still wins: its plugin applies it after this file is loaded.
    settings.load_profile("ci" if os.environ.get("CI") else "local")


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

REPO_ROOT = Path(__file__).resolve().parent.parent

# Fixtures that need the model. item.fixturenames is the transitive closure, so a test using
# a fixture built on one of these is gated too.
_MODEL_FIXTURES = frozenset({"model_path", "lm"})


def pytest_collection_modifyitems(config, items):
    problem = None
    for item in items:
        # A test that asks for a model fixture needs the model whether or not it is marked.
        uses_model = not _MODEL_FIXTURES.isdisjoint(getattr(item, "fixturenames", ()))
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
    """The Wrist_Model loaded once per session (no hash pin); skip if unavailable.

    Under --require-opensim with OpenSim/model unavailable it returns None: every test using
    it has had its body replaced by a failure at collection, so it reports FAILED, not ERROR
    (a session fixture cannot see the per-test stash).
    That None is only safe for direct fixture requests (a test parameter or another fixture's
    argument), which the collection gate sees. `request.getfixturevalue("lm")` is invisible to
    the gate, so under --require-opensim it would get None: do not use it.
    Treat it as read-only: a test that changes the model must load its own copy.
    """
    problem = _opensim_problem()
    if problem:
        if request.config.getoption("--require-opensim"):
            return None
        pytest.skip(problem)
    from griplab.osim.model import load_model

    return load_model(Path(os.environ["GRIPLAB_MODEL"]), None)


@pytest.fixture(scope="session")
def _backend_session(lm):
    """One OpenSimBackend per session (construction re-initialises the model, which is slow)."""
    if lm is None:
        return None
    from griplab.osim.backend import OpenSimBackend

    b = OpenSimBackend(lm)
    return b, b.current_pose()


@pytest.fixture
def backend(_backend_session):
    """The session OpenSimBackend; its pose is reset to the model defaults before and after each test.

    Like `lm`, it yields None under --require-opensim when OpenSim or the model is missing; only
    request it directly (never via `request.getfixturevalue`), so the gate replaces the test body.
    """
    if _backend_session is None:
        yield None  # gated under --require-opensim: the test body is already a failure
        return
    b, home = _backend_session
    b.set_pose(home)
    yield b
    b.set_pose(home)


@pytest.fixture
def fresh_backend(lm):
    """A new OpenSimBackend on a private copy of the model, for order-independent comparisons.

    OpenSim results are bit-exact for the same call sequence on a fresh model but can differ
    by ~3e-11 N·m depending on earlier calls, so tests comparing against a reference must not
    use the shared `backend`. Like `lm`, it is None under --require-opensim when unavailable.
    """
    if lm is None:
        return None
    from model_helpers import backend_for, model_copy

    return backend_for(lm, model_copy(lm))


@pytest.fixture
def first_case():
    from griplab.core.case import load_case

    return load_case(REPO_ROOT / "cases" / "first_case_load_only.json")


@pytest.fixture
def finger0():
    """Analytic PlanarFinger (default lengths) at the all-zero pose."""
    from griplab.core.analytic import PlanarFinger

    f = PlanarFinger()
    f.set_pose({n: 0.0 for n in f.independent_coordinates()})
    return f
