"""Framed lines `$<TYPE>,<fields>*XX` (see docs/PROTOCOL.md)."""
from __future__ import annotations


class FrameError(Exception):
    """Line starting with `$` but with a broken frame; `reason` = "checksum" | "format"."""

    def __init__(self, reason: str):
        super().__init__(reason)
        self.reason = reason


def xor(payload: str) -> int:
    x = 0
    for b in payload.encode("ascii", "replace"):
        x ^= b
    return x


def frame(payload: str) -> str:
    """Payload without `$`/`*` -> complete line without line terminator."""
    return f"${payload}*{xor(payload):02X}"


def split(line: str) -> list[str] | None:
    """Framed line -> fields (first = type). None for text lines without `$`.

    Raises FrameError on a bad checksum or format.
    """
    line = line.strip()
    if not line.startswith("$"):
        return None
    star = line.rfind("*")
    if star < 0 or len(line) != star + 3:
        raise FrameError("format")
    body = line[1:star]
    try:
        cks = int(line[star + 1:], 16)
    except ValueError:
        raise FrameError("format") from None
    if xor(body) != cks:
        raise FrameError("checksum")
    return body.split(",")


def opt_int(s: str | None) -> int | None:
    return None if s is None or s == "" else int(s)


def opt_float(s: str | None) -> float | None:
    return None if s is None or s == "" else float(s)
