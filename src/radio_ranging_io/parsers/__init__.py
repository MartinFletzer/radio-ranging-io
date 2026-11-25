"""Parsers per device type. A parser turns a raw line into a `Parsed` (without time mapping);
the measurement types are built by `pipeline.DeviceProcessor`."""
from __future__ import annotations

from dataclasses import dataclass, field


class ParseError(Exception):
    """Line rejected; `reason` = "checksum" | "format" | "unknown"."""

    def __init__(self, reason: str, detail: str = "", seq: int | None = None):
        super().__init__(f"{reason}: {detail}" if detail else reason)
        self.reason = reason
        self.seq = seq    # line counter of a valid frame of unknown type (keeps gap counting)


@dataclass
class Parsed:
    typ: str                      # line type, e.g. "LRX", "IMU", "RNG"
    seq: int | None = None        # firmware sequence number (LoRa v1)
    clock_t_us: int | None = None # device time usable as a clock-mapping sample point
    meas_t_us: int | None = None  # measurement time in device time (None: none)
    f: dict = field(default_factory=dict)
