# opensim ships no type information and is not installed in CI. This stub makes every name in it
# `Any`, so pyright gives the same result with and without OpenSim.
from typing import Any

def __getattr__(name: str) -> Any: ...
