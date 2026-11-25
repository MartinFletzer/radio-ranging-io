"""Command line `radio-ranging-io` (see docs/PROTOCOL.md)."""
from __future__ import annotations

import argparse
import collections
import datetime
import logging
import signal
import statistics
import sys
import threading
import time

from . import __version__


def cmd_record(a) -> int:
    from .box import Box
    box = Box.from_config(a.config)
    path = box.start(record_dir=a.dir)
    print(f"Recording: {path}", flush=True)
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    counts = collections.Counter()
    box.on(object, lambda m: counts.update([type(m).__name__]))
    t_end = time.monotonic() + a.duration if a.duration else None
    last = time.monotonic()
    while not stop.wait(0.5):
        if t_end and time.monotonic() >= t_end:
            break
        if a.verbose and time.monotonic() - last >= 10:
            last = time.monotonic()
            print(dict(counts), {n: (round(s.residual_us or -1, 1), s.ok)
                                 for n, s in box.clock_status().items()}, flush=True)
    box.stop()
    for n, s in box.stats().items():
        print(f"{n}: {vars(s)}")
    return 0


def _starts(msgs) -> str:
    """Restarts of a remote device: count and estimated start times (UTC) with reset cause."""
    r = [m for m in msgs if m.restarted]
    if not r:
        return ", restarts 0"
    when = ", ".join(
        (datetime.datetime.fromtimestamp(m.boot_utc_ns / 1e9, datetime.timezone.utc)
         .strftime("%H:%M:%SZ") if m.boot_utc_ns is not None else "?")
        + (f" ({m.reset_hex})" if m.reset_hex else "") for m in r)
    return f", restarts {len(r)}: started {when}"


def _info(session: str, refit: bool) -> int:
    from .box import load_session_config, replay_all
    from .recorder import read_session
    from .types import AnchorSighting, Range, RangeExchange, StationStatus
    sess = read_session(session)
    cfg = load_session_config(session)
    ms = replay_all(session, refit=refit, cfg=cfg)
    print(f"Recording {session}")
    print(f"  start {sess.get('start_utc')}, end {sess.get('end_utc')}, library "
          f"{sess.get('library_version')}, host {sess.get('host')}")
    by_dev = collections.defaultdict(list)
    for m in ms:
        by_dev[m.device].append(m)
    for dev, lst in by_dev.items():
        timed = [m.t_mono_ns for m in lst if m.t_mono_ns is not None]
        dur = (max(timed) - min(timed)) / 1e9 if timed else 0
        types = collections.Counter(type(m).__name__ for m in lst)
        print(f"  {dev}: {dur:.0f} s; " + ", ".join(f"{k} {v}" + (f" ({v / dur:.1f}/s)" if dur
                                                                      else "")
                                             for k, v in sorted(types.items())))
        rs = [m for m in lst if isinstance(m, Range)]
        if rs:
            st = collections.Counter(m.status.value for m in rs)
            print("    range status: " + ", ".join(f"{k} {v}" for k, v in st.most_common()))
            for aid in sorted({m.anchor_id for m in rs}):
                v = [m.range_m for m in rs if m.anchor_id == aid and m.range_m is not None
                     and m.status.value == "ok"]
                if len(v) > 1:
                    ts = sorted(m.t_mono_ns for m in rs if m.anchor_id == aid
                                and m.status.value == "ok" and m.t_mono_ns is not None)
                    gap = max((b - a for a, b in zip(ts, ts[1:])), default=0) / 1e9
                    print(f"    {aid}: {len(v)} OK, median {statistics.median(v):.2f} m, "
                          f"std {statistics.pstdev(v):.2f} m, longest pause {gap:.1f} s")
        ex = [m for m in lst if isinstance(m, RangeExchange)]
        if ex:
            st = collections.Counter(m.status.value for m in ex)
            print("    exchanges: " + ", ".join(f"{k} {v}" for k, v in st.most_common()))
        sight = [m for m in lst if isinstance(m, AnchorSighting)]
        for aid in sorted({m.anchor_id for m in sight}):
            a = [m for m in sight if m.anchor_id == aid]
            mv = [m.vbatt_mv for m in a if m.vbatt_mv is not None]
            print(f"    sighting {aid} ({a[-1].site_id or '-'}): {len(a)}x, "
                  + (f"battery {mv[0]}..{mv[-1]} mV (min {min(mv)})" if mv else "no battery")
                  + _starts(a))
        sts = [m for m in lst if isinstance(m, StationStatus)]
        for sid in sorted({m.source_id for m in sts}, key=lambda s: int(s.split(":")[1])):
            a = [m for m in sts if m.source_id == sid]
            uids = sorted({m.uid for m in a if m.uid})
            rates = "/".join(f"{k}:{v}" for k, v in sorted(a[-1].rates.items())) or "-"
            print(f"    station {sid}: {len(a)} replies, uid {','.join(uids)}"
                  + (" (NUMBER USED TWICE)" if len(uids) > 1 else "")
                  + f", fw {a[-1].fw}, uptime {a[-1].uptime_s} s, reset {a[-1].reset_hex}, "
                  f"hears {rates}" + _starts(a))
        ok = sum(1 for m in lst if m.clock_ok)
        print(f"    clock settled: {ok} of {len(lst)} measurements")
    # statistics from a second pass (the counters live in the processor)
    from .box import _merged_lines, _processors
    procs = _processors(cfg)
    for rx_mono, rx_real, dev, stream, line in _merged_lines(session, cfg):
        procs[dev].feed(rx_mono, rx_real, stream, line)
    for n, p in procs.items():
        s = p.stats
        st = p.clock.status()
        print(f"  {n}: lines {s.lines}, text {s.text_lines}, bad checksum {s.bad_checksum}, "
              f"bad format {s.bad_format}, unknown {s.unknown_type}, gaps {s.seq_gaps} "
              f"({s.seq_lost} lines), restarts {s.restarts}, startup skipped "
              f"{s.skipped_startup}, disconnects {s.reconnects}, "
              f"log dropped {s.log_dropped}")
        res = "-" if st.residual_us is None else f"{st.residual_us:.0f} us"
        print(f"    clock at end: epoch {st.epoch}, drift {st.drift_ppm:+.1f} ppm, "
              f"residual {res}, ok {st.ok}")
    return 0


def cmd_info(a) -> int:
    return _info(a.session, a.refit)


def cmd_export(a) -> int:
    from .export import export
    for name, (path, n) in export(a.session, a.out, a.format, a.refit).items():
        print(f"{name}: {n} rows -> {path}")
    return 0


def cmd_selftest(a) -> int:
    from .selftest import run
    return run()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="radio-ranging-io", description=__doc__)
    ap.add_argument("--version", action="version", version=__version__)
    ap.add_argument("-v", "--verbose", action="store_true")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("record", help="record only")
    p.add_argument("config", help="box.yaml")
    p.add_argument("--dir", help="directory for recordings (default ~/radio_ranging_sessions)")
    p.add_argument("--duration", type=float, help="seconds; otherwise until Ctrl-C/SIGTERM")
    p.set_defaults(fn=cmd_record)
    p = sub.add_parser("info", help="duration, rates, gaps, restarts, clock mapping")
    p.add_argument("session")
    p.add_argument("--refit", action="store_true")
    p.set_defaults(fn=cmd_info)
    p = sub.add_parser("export", help="one table per measurement type")
    p.add_argument("session")
    p.add_argument("--out")
    p.add_argument("--format", choices=("csv", "parquet"), default="csv")
    p.add_argument("--refit", action="store_true")
    p.set_defaults(fn=cmd_export)
    p = sub.add_parser("selftest", help="check parsers and clock mapping without hardware")
    p.set_defaults(fn=cmd_selftest)
    a = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO if a.verbose else logging.WARNING,
                        format="%(levelname)s %(message)s")
    return a.fn(a)


if __name__ == "__main__":
    sys.exit(main())
