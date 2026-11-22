"""Synthetic devices for tests without hardware: offset, drift, transfer delay, restart.
Generates raw lines like the firmware, as a recording or over a pseudo-terminal.
"""
from __future__ import annotations

import os
import random
import threading
import time

import yaml

from . import semtech
from .framing import frame
from .pipeline import make_marker


class SimClock:
    """Device time from true time: dev_t = (t - boot) * (1 + drift)."""

    def __init__(self, boot_s: float, drift_ppm: float, resolution_us: int = 1):
        self.boot_s, self.drift, self.res = boot_s, drift_ppm * 1e-6, resolution_us

    def dev_us(self, t_s: float) -> int:
        us = int((t_s - self.boot_s) * (1 + self.drift) * 1e6)
        return us - us % self.res


def _delay_lora(rng: random.Random, t_s: float, extra_s: float = 0.0) -> float:
    """Log thread every 20 ms, plus a few ms of USB/ST-LINK."""
    nxt = (int(t_s / 0.02) + 1) * 0.02
    return nxt - t_s + extra_s + rng.expovariate(1 / 0.002)


def lora_v1(duration_s: float, drift_ppm: float = -576.0, boot_s: float = -100.0,
            node: int = 48, station: int = 1, seed: int = 1, restart_at_s: float | None = None,
            true_dist_m: float = 2.0):
    """Lines (true receive time in s, line) of a vehicle node ranging to one station, format v1."""
    rng = random.Random(seed)
    clk = SimClock(boot_s, drift_ppm)
    gen = 0           # run since the last restart; seq is assigned in output order
    meas = 0
    out = []

    def emit(t_ev, payload, extra=0.0):
        out.append((t_ev + _delay_lora(rng, t_ev, extra), gen, payload))

    for fr in range(int(duration_s)):
        t = float(fr)
        if restart_at_s is not None and t >= restart_at_s and clk.boot_s < restart_at_s:
            clk = SimClock(restart_at_s, drift_ppm)
            gen += 1
        d = clk.dev_us
        if fr % 5 == 0:
            emit(t + 0.001, f"LRS,1,{{seq}},{d(t)},{int((t - clk.boot_s))},sim,F,{node},7,2450,"
                            f"10,4,,00000005,1,1,1,1,1000")
            emit(t + 0.004, f"LRY,1,{{seq}},{d(t + 0.004)},{fr},{station},S,1,0,0,0,"
                            f"96950.0,24.5,-45.0,12.5,-49,408,1,1000")
            emit(t + 0.03, f"LRE,1,{{seq}},{d(t + 0.03)},{fr},OK,3570,500,")
        emit(t + 0.08, f"LRB,1,{{seq}},{d(t + 0.08)},OK,96960.00,24.20,")
        t0 = t + 0.09
        raws = []
        for k in range(10):
            te = t0 + k * 0.005
            raw = int((true_dist_m - 2.2) / semtech.M_PER_RAW + rng.gauss(0, 60))
            raws.append((raw, 104))
            emit(te, f"LRX,1,{{seq}},{d(te)},{station},{meas},{k},{2402 + 2 * k},OK,{raw},104,"
                     f"3306,", extra=0.05 - k * 0.005)
        dr = [semtech.raw_to_m(r) for r, _ in raws]
        dc = [x + semtech.level_corr(rr) for x, (_, rr) in zip(dr, raws)]
        mc = semtech.median(dc)
        emit(t0, f"LRR,1,{{seq}},{d(t0)},{station},{meas},OK,10,10,10,48979,"
                 f"{semtech.median(dr):.2f},{mc:.2f},{semtech.poly(mc):.2f},1.00,104.0,",
             extra=0.06)
        meas += 1
    out.sort(key=lambda x: (x[1], x[0]))
    res, seq, last_gen = [], 0, 0
    for t_rx, g, payload in out:
        if g != last_gen:
            seq, last_gen = 0, g
        res.append((t_rx, frame(payload.replace("{seq}", str(seq)))))
        seq += 1
    res.sort(key=lambda x: x[0])
    return res


def imu(duration_s: float, drift_ppm: float = 30.0, boot_s: float = -50.0, rate_hz: float = 208,
        jitter_s: float = 0.005, seed: int = 2):
    rng = random.Random(seed)
    clk = SimClock(boot_s, drift_ppm)
    out = []
    n = int(duration_s * rate_hz)
    for i in range(n):
        t = i / rate_hz
        line = frame(f"IMU,{clk.dev_us(t)},10,-20,4100,1,-2,3,512")
        out.append((t + 0.0005 + rng.expovariate(1 / jitter_s) * 0.2, line))
    out.sort(key=lambda x: x[0])
    return out


def write_session(path: str, box_yaml: str, streams: dict, mono0_ns: int = 10**12,
                  real0_ns: int = 1_795_000_000 * 10**9, extra_files: dict | None = None) -> str:
    """Write a recording like Box.start() does. streams: name -> [(t_s, line)]."""
    os.makedirs(path, exist_ok=True)
    sources = {"box.yaml": box_yaml, **(extra_files or {})}
    with open(os.path.join(path, "session.yaml"), "w", encoding="utf-8") as f:
        yaml.safe_dump({"box_id": "sim", "config_files": sources}, f, allow_unicode=True)
    for name, lines in streams.items():
        with open(os.path.join(path, f"{name}.log"), "w", encoding="utf-8") as f:
            t_open = (lines[0][0] if lines else 0.0) - 2.0
            f.write(f"{mono0_ns + int(t_open * 1e9)} {real0_ns + int(t_open * 1e9)} "
                    f"{make_marker('open', 'sim')}\n")
            for t, line in lines:
                f.write(f"{mono0_ns + int(t * 1e9)} {real0_ns + int(t * 1e9)} {line}\n")
    return path


class PtyDevice:
    """Plays lines in real time over a pseudo-terminal (end-to-end tests)."""

    def __init__(self, lines, speed: float = 1.0):
        import pty
        self.master, self.slave = pty.openpty()
        import tty
        tty.setraw(self.slave)
        self.port = os.ttyname(self.slave)
        self.lines, self.speed = lines, speed
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.thread.start()
        return self

    def _run(self):
        t0 = time.monotonic()
        first = self.lines[0][0] if self.lines else 0.0
        for t, line in self.lines:
            if self.stop.is_set():
                return
            dt = (t - first) / self.speed - (time.monotonic() - t0)
            if dt > 0:
                time.sleep(dt)
            os.write(self.master, (line + "\n").encode())

    def close(self):
        self.stop.set()
        if self.thread.is_alive():
            self.thread.join(1)
        for fd in (self.master, self.slave):
            try:
                os.close(fd)
            except OSError:
                pass
