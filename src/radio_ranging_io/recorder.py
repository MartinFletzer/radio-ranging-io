"""Recording (see docs/PROTOCOL.md). One file `<stream>.log` per port with lines
`<rx_mono_ns> <rx_real_ns> <raw line>`, plus `tx.log`, `clock.log`, `session.yaml`."""
from __future__ import annotations

import datetime
import json
import os
import platform
import threading
import time

import yaml

from . import __version__


def new_session_dir(record_dir: str) -> str:
    stamp = datetime.datetime.now().strftime("%Y-%m-%dT%H-%M-%S")
    path = os.path.join(record_dir, stamp)
    n = 1
    while os.path.exists(path):
        n += 1
        path = os.path.join(record_dir, f"{stamp}_{n}")
    os.makedirs(path)
    return path


class Recorder:
    FLUSH_S = 0.1

    def __init__(self, path: str, cfg, extra: dict | None = None):
        self.path = path
        self.cfg = cfg
        self.lock = threading.Lock()
        self.files: dict = {}
        self.session = {
            "start_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
            "end_utc": None,
            "host": platform.node(),
            "library_version": __version__,
            "box_id": cfg.box_id,
            "devices": {n: {"type": d.type, "format": d.format if d.type != "ble_board" else None,
                            "node": d.node,
                            "ports": {p.stream: {"path": p.path, "real_path": os.path.realpath(p.path),
                                                 "baud": p.baud, "parse": p.parse}
                                      for p in d.ports()}}
                        for n, d in cfg.devices.items()},
            "config_files": dict(cfg.source_files),
        }
        if extra:
            self.session.update(extra)
        self._write_session()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._flusher, name="recorder-flush", daemon=True)
        self._thread.start()

    def _file(self, name: str):
        f = self.files.get(name)
        if f is None:
            f = self.files[name] = open(os.path.join(self.path, name), "a", encoding="utf-8",
                                        buffering=1 << 16)
        return f

    def write(self, stream: str, rx_mono: int, rx_real: int, line: str) -> None:
        with self.lock:
            self._file(f"{stream}.log").write(f"{rx_mono} {rx_real} {line}\n")

    def write_tx(self, device: str, rx_mono: int, rx_real: int, line: str) -> None:
        with self.lock:
            self._file("tx.log").write(f"{rx_mono} {rx_real} {device} {line}\n")

    def write_clock(self, entry: dict) -> None:
        with self.lock:
            self._file("clock.log").write(json.dumps(entry, sort_keys=True) + "\n")

    def update_device(self, device: str, **info) -> None:
        with self.lock:
            self.session["devices"][device].update(info)

    def _flusher(self):
        while not self._stop.wait(self.FLUSH_S):
            with self.lock:
                for f in self.files.values():
                    f.flush()

    def _write_session(self):
        tmp = os.path.join(self.path, "session.yaml.tmp")
        with open(tmp, "w", encoding="utf-8") as f:
            yaml.safe_dump(self.session, f, allow_unicode=True, sort_keys=False)
        os.replace(tmp, os.path.join(self.path, "session.yaml"))

    def close(self, stats: dict | None = None) -> None:
        self._stop.set()
        self._thread.join(1)
        with self.lock:
            for f in self.files.values():
                f.close()
            self.files.clear()
            self.session["end_utc"] = datetime.datetime.now(datetime.timezone.utc).isoformat()
            if stats:
                self.session["stats"] = stats
            self._write_session()


def read_session(path: str) -> dict:
    with open(os.path.join(path, "session.yaml"), encoding="utf-8") as f:
        return yaml.safe_load(f)


def read_log(path: str):
    """Lines of a .log file as (rx_mono, rx_real, text). Skips a truncated last line."""
    with open(path, encoding="utf-8", errors="backslashreplace") as f:
        for row in f:
            row = row.rstrip("\n")
            parts = row.split(" ", 2)
            if len(parts) < 2:
                continue
            try:
                yield int(parts[0]), int(parts[1]), parts[2] if len(parts) > 2 else ""
            except ValueError:
                continue


def now() -> tuple[int, int]:
    return time.monotonic_ns(), time.time_ns()
