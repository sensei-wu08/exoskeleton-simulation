"""griplab: static finger-actuator force calculator."""
from pathlib import Path

__version__ = "0.1.0"

# src/griplab/__init__.py -> repo root is two levels above the package directory.
REPO_ROOT: Path = Path(__file__).resolve().parents[2]
