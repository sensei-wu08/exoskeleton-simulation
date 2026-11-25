"""SHA-256 text normalisation shared by the case parser and the OpenSim environment layer. Pure Python."""

from __future__ import annotations

_HEX = frozenset("0123456789abcdef")


def normalise_sha256(value: str | None) -> str | None:
    """Strip surrounding whitespace and lower-case a 64-character hex SHA-256.

    None stays None; anything else that is not 64 hexadecimal characters raises ValueError.
    """
    if value is None:
        return None
    text = str(value).strip().lower()
    if len(text) != 64 or not _HEX.issuperset(text):
        raise ValueError(f"expected a 64-character hexadecimal SHA-256, got {value!r}")
    return text
