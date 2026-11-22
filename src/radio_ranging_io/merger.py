"""Global ordering by measurement time with a fixed delay (see docs/PROTOCOL.md)."""
from __future__ import annotations

import heapq
import itertools


class TimeOrderedMerger:
    """Emit measurements ordered by `t_mono_ns` once the receive time is `delay_s` ahead.

    Measurements without a measurement time (t_mono_ns None) are ordered by their receive
    time. A measurement arriving more than `delay_s` after its measurement time is still
    emitted (then out of order) and counted in `late`.
    """

    def __init__(self, delay_s: float = 1.5):
        self.delay_ns = int(delay_s * 1e9)
        self.heap: list = []
        self.counter = itertools.count()
        self.last_out: int | None = None
        self.late = 0

    @staticmethod
    def _key(m) -> int:
        return m.t_mono_ns if m.t_mono_ns is not None else m.rx_mono_ns

    def push(self, m) -> list:
        heapq.heappush(self.heap, (self._key(m), next(self.counter), m))
        return self._pop_until(m.rx_mono_ns - self.delay_ns)

    def _pop_until(self, limit: int) -> list:
        out = []
        while self.heap and self.heap[0][0] <= limit:
            k, _, m = heapq.heappop(self.heap)
            if self.last_out is not None and k < self.last_out:
                self.late += 1
            else:
                self.last_out = k
            out.append(m)
        return out

    def flush(self) -> list:
        return self._pop_until(2 ** 63)
