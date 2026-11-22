"""Clock mapping: device time -> host CLOCK_MONOTONIC (see docs/PROTOCOL.md).

Per device `t_mono = dev_t + a + s * (dev_t - ref)` (all in ns). Transmission can only add
delay, so the lower envelope of `rx - dev_t` is the wanted mapping plus the minimum transport
delay. Sliding window W split into bins B: take the minimum of each bin and fit a line through
the minima (least squares). Causal: a measurement is mapped with the state valid when its line
arrives, identically live and in replay.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

from .types import ClockStatus


@dataclass
class Fit:
    ref_us: int          # reference point (first device time of the epoch)
    a_ns: float          # rx - dev_t at ref
    s: float             # drift (dimensionless)
    residual_us: float | None
    n: int


def fit_line(points: list[tuple[int, float]], ref_us: int) -> Fit:
    """Fit a line through (dev_t_us, diff_ns)."""
    n = len(points)
    xs = [(t - ref_us) * 1000.0 for t, _ in points]
    ys = [d for _, d in points]
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    s = 0.0 if sxx == 0 else sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
    a = my - s * mx
    res = math.sqrt(sum((y - a - s * x) ** 2 for x, y in zip(xs, ys)) / n) / 1000.0
    return Fit(ref_us, a, s, res, n)


class ClockMapper:
    def __init__(self, window_s: float = 60.0, bin_s: float = 2.0, min_bins: int = 5,
                 threshold_us: float = 5000.0, fixed: dict | None = None):
        self.bin_us = int(bin_s * 1e6)
        self.max_bins = max(int(round(window_s / bin_s)), min_bins)
        self.min_bins = min_bins
        self.threshold_us = threshold_us
        self.fixed = fixed            # epoch -> Fit (replay with refit)
        self.epoch = -1
        self.all_bins: dict[int, list] = {}   # epoch -> all completed bin minima (for refit)
        self.new_epoch()

    def new_epoch(self) -> None:
        self.epoch += 1
        self.ref_us: int | None = None
        self.cur_bin: int | None = None
        self.cur_min: tuple[int, float] | None = None
        self.bins: deque = deque(maxlen=self.max_bins)
        self.min_diff: float | None = None
        self.fit: Fit | None = None
        self.n_points = 0
        self.all_bins[self.epoch] = []

    def add_point(self, dev_t_us: int, rx_ns: int) -> Fit | None:
        """Add a sample point; returns the new fit when a bin was completed."""
        if self.ref_us is None:
            self.ref_us = dev_t_us
        diff = rx_ns - dev_t_us * 1000.0
        self.n_points += 1
        if self.min_diff is None or diff < self.min_diff:
            self.min_diff = diff
        b = dev_t_us // self.bin_us
        done = None
        if self.cur_bin is None:
            self.cur_bin, self.cur_min = b, (dev_t_us, diff)
        elif b == self.cur_bin:
            if diff < self.cur_min[1]:
                self.cur_min = (dev_t_us, diff)
        elif b > self.cur_bin:
            self.bins.append(self.cur_min)
            self.all_bins[self.epoch].append(self.cur_min)
            self.cur_bin, self.cur_min = b, (dev_t_us, diff)
            if len(self.bins) >= 2:
                self.fit = fit_line(list(self.bins), self.ref_us)
            done = self.fit
        else:
            # point from an older bin (lines do not arrive in measurement-time order)
            for i, (t, d) in enumerate(self.bins):
                if t // self.bin_us == b and diff < d:
                    self.bins[i] = (dev_t_us, diff)
        return done

    def ok(self) -> bool:
        if self.fixed is not None:
            f = self.fixed.get(self.epoch)
            return f is not None and f.n >= self.min_bins and (f.residual_us or 0) < self.threshold_us
        return (self.fit is not None and len(self.bins) >= self.min_bins
                and self.fit.residual_us is not None and self.fit.residual_us < self.threshold_us)

    def map(self, dev_t_us: int) -> tuple[int | None, bool]:
        """Device time -> (t_mono_ns, ok)."""
        f = self.fixed.get(self.epoch) if self.fixed is not None else None
        if f is None and self.fixed is None and self.fit is not None and len(self.bins) >= 2:
            f = self.fit
        if f is not None:
            t = dev_t_us * 1000.0 + f.a_ns + f.s * (dev_t_us - f.ref_us) * 1000.0
            return int(round(t)), self.ok()
        if self.min_diff is None:
            return None, False
        return int(round(dev_t_us * 1000.0 + self.min_diff)), False

    def status(self) -> ClockStatus:
        f = self.fixed.get(self.epoch) if self.fixed is not None else self.fit
        if f is None:
            return ClockStatus(self.epoch, self.min_diff, 0.0, None, self.n_points, False)
        # rate of the device clock relative to the host: negative = device clock runs slow
        drift_ppm = (1.0 / (1.0 + f.s) - 1.0) * 1e6
        return ClockStatus(self.epoch, f.a_ns, drift_ppm, f.residual_us, self.n_points, self.ok())

    def final_fits(self) -> dict:
        """For refit: per epoch, a line through all bin minima (including the last one)."""
        out = {}
        for ep, pts in self.all_bins.items():
            pts = list(pts)
            if ep == self.epoch and self.cur_min is not None:
                pts.append(self.cur_min)
            if len(pts) >= 2:
                out[ep] = fit_line(pts, pts[0][0])
        return out
