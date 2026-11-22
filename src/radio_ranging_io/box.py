"""Box: read devices live (Box) or replay a recording (ReplayBox), same API
(see docs/PROTOCOL.md)."""
from __future__ import annotations

import concurrent.futures
import glob
import heapq
import logging
import os
import queue
import threading
import time

from . import framing
from .config import BoxConfig, config_from_text, load_config
from .pipeline import DeviceProcessor, make_marker
from .recorder import Recorder, new_session_dir, now, read_log, read_session
from .types import CommandReply

log = logging.getLogger("radio_ranging_io")

DEFAULT_RECORD_DIR = os.environ.get("RADIO_RANGING_IO_RECORD_DIR",
                                    os.path.expanduser("~/radio_ranging_sessions"))
_END = object()


class _Base:
    """Shared part: queue, iterator, callbacks, configuration queries."""

    def __init__(self, cfg: BoxConfig):
        self.cfg = cfg
        self.q: queue.Queue = queue.Queue()
        self.procs: dict[str, DeviceProcessor] = {}
        self._callbacks: dict = {}
        self._dispatcher: threading.Thread | None = None
        self._iterating = False
        self._stopped = threading.Event()
        self.callback_slow = 0

    # Output
    def measurements(self, timeout: float = 1.0):
        """Blocking iterator over all measurements; ends after stop() or at the end of a replay."""
        if self._callbacks:
            raise RuntimeError("measurements() and on() are mutually exclusive")
        self._iterating = True
        stopped_since = None
        while True:
            try:
                m = self.q.get(timeout=timeout)
            except queue.Empty:
                # After stop() the reader threads still deliver their final message (status
                # "disconnected", also in the recording); _END marks the end. Only if _END
                # never arrives (stop() hangs), give up after 10 s anyway.
                if self._stopped.is_set():
                    stopped_since = stopped_since or time.monotonic()
                    if time.monotonic() - stopped_since > 10:
                        return
                continue
            if m is _END:
                return
            yield m

    def on(self, mtype, callback) -> None:
        """Callback per measurement type (class or tuple of classes); runs in dispatch thread."""
        if self._iterating:
            raise RuntimeError("measurements() and on() are mutually exclusive")
        self._callbacks.setdefault(mtype, []).append(callback)
        if self._dispatcher is None:
            self._dispatcher = threading.Thread(target=self._dispatch, name="dispatch",
                                                daemon=True)
            self._dispatcher.start()

    def _dispatch(self):
        while True:
            m = self.q.get()
            if m is _END:
                return
            for mtype, cbs in self._callbacks.items():
                if isinstance(m, mtype):
                    for cb in cbs:
                        t0 = time.monotonic()
                        try:
                            cb(m)
                        except Exception:
                            log.exception("callback for %s", type(m).__name__)
                        if time.monotonic() - t0 > 0.1:
                            self.callback_slow += 1
                            log.warning("callback for %s blocked (%.0f ms)", type(m).__name__,
                                        (time.monotonic() - t0) * 1e3)

    def wait(self, timeout: float | None = None) -> bool:
        """Wait for the callbacks to finish (replay)."""
        if self._dispatcher:
            self._dispatcher.join(timeout)
            return not self._dispatcher.is_alive()
        return True

    # Queries
    def clock_status(self) -> dict:
        return {n: p.clock.status() for n, p in self.procs.items()}

    def stats(self) -> dict:
        return {n: p.stats for n, p in self.procs.items()}

    def anchors(self) -> list:
        return list(self.cfg.anchors)

    def lever_arms(self) -> dict:
        return dict(self.cfg.frames)

    def imu_noise(self):
        return self.cfg.imu_noise


class Box(_Base):
    """Live operation. One reader thread per serial port; recording is always on."""

    def __init__(self, cfg: BoxConfig):
        super().__init__(cfg)
        self.recorder: Recorder | None = None
        self.session_dir: str | None = None
        self._threads: list[threading.Thread] = []
        self._serials: dict = {}
        self._dev_locks = {n: threading.Lock() for n in cfg.devices}
        self._cmd_seq = 0
        self._pending: dict = {}
        self._cmd_lock = threading.Lock()

    @classmethod
    def from_config(cls, path: str) -> "Box":
        return cls(load_config(path))

    @staticmethod
    def replay(path: str, speed: float = 1.0, refit: bool = False) -> "ReplayBox":
        return ReplayBox(path, speed=speed, refit=refit)

    def start(self, record_dir: str | None = None) -> str:
        self.session_dir = new_session_dir(record_dir or DEFAULT_RECORD_DIR)
        self.recorder = Recorder(self.session_dir, self.cfg)
        for name, dev in self.cfg.devices.items():
            self.procs[name] = DeviceProcessor(dev, self.cfg, on_clock=self.recorder.write_clock)
            for port in dev.ports():
                t = threading.Thread(target=self._reader, args=(port,), daemon=True,
                                     name=f"read-{port.stream}")
                self._threads.append(t)
                t.start()
        return self.session_dir

    def _handle(self, port, rx_mono, rx_real, line):
        self.recorder.write(port.stream, rx_mono, rx_real, line)
        with self._dev_locks[port.device]:
            ms = self.procs[port.device].feed(rx_mono, rx_real, port.stream, line)
        for m in ms:
            if isinstance(m, CommandReply) and m.cmd_seq is not None:
                fut = self._pending.pop((port.device, m.cmd_seq), None)
                if fut is not None and not fut.done():
                    fut.set_result(m)
            if m.__class__.__name__ == "DeviceStatus" and m.fw:
                self.recorder.update_device(port.device, fw=m.fw)
            if m.__class__.__name__ == "DeviceStatus" and m.state == "info":
                self.recorder.update_device(port.device, info=dict(m.info))   # BLE v13 $CSI
            self.q.put(m)

    def _reader(self, port):
        import serial
        while not self._stopped.is_set():
            try:
                s = serial.Serial(port.path, port.baud, timeout=0.05, exclusive=True)
            except (serial.SerialException, OSError) as e:
                log.debug("%s: %s", port.path, e)
                if self._stopped.wait(1.0):
                    return
                continue
            self._serials[port.stream] = s
            self._handle(port, *now(), make_marker("open", port.path))
            self._ask_info(port)
            t_open = time.monotonic()
            got_line = warned = False
            buf = b""
            try:
                while not self._stopped.is_set():
                    chunk = s.read(s.in_waiting or 1)
                    if not chunk:
                        if (port.parse and not got_line and not warned
                                and time.monotonic() - t_open > self.cfg.no_data_s):
                            warned = True
                            self._handle(port, *now(), make_marker("no_data", port.path))
                        continue
                    rx_mono, rx_real = now()
                    buf += chunk
                    *lines, buf = buf.split(b"\n")
                    for raw in lines:
                        got_line = True
                        line = raw.rstrip(b"\r").decode("utf-8", "backslashreplace")
                        self._handle(port, rx_mono, rx_real, line)
            except (serial.SerialException, OSError) as e:
                self._handle(port, *now(), make_marker("close", str(e).replace("\n", " ")))
                self._serials.pop(port.stream, None)
                try:
                    s.close()
                except Exception:
                    pass
                if self._stopped.wait(1.0):
                    return
                continue
            self._handle(port, *now(), make_marker("close", "stop"))
            s.close()
            self._serials.pop(port.stream, None)
            return

    def _ask_info(self, port) -> None:
        """BLE v13: send `INFO` after settling, the $CSI sent at startup is usually missed.
        Firmware before v13 answers `$NAK,...,VERB`: that means "old firmware", not an error."""
        dev = self.cfg.devices[port.device]
        if dev.type != "ble_board" or not port.parse or dev.ports()[0].stream != port.stream:
            return

        def ask():
            try:
                self.send(port.device, "INFO")
            except (ConnectionError, OSError) as e:
                log.debug("%s: INFO not sent: %s", port.device, e)

        t = threading.Timer(self.cfg.settle_s + 0.5, ask)
        t.daemon = True
        t.start()

    def send(self, device: str, verb: str, *args) -> concurrent.futures.Future:
        """Command `$CMD,<seq>,<verb>[,args]*XX`; returns a Future with the reply ($ACK/$NAK)."""
        dev = self.cfg.devices[device]
        if dev.type != "ble_board":
            raise NotImplementedError(f"{device}: firmware has no command input yet")
        stream = dev.ports()[0].stream
        s = self._serials.get(stream)
        if s is None:
            raise ConnectionError(f"{device}: port not open")
        with self._cmd_lock:
            self._cmd_seq += 1
            seq = self._cmd_seq
        line = framing.frame(",".join(["CMD", str(seq), verb, *map(str, args)]))
        fut: concurrent.futures.Future = concurrent.futures.Future()
        self._pending[(device, seq)] = fut
        self.recorder.write_tx(device, *now(), line)
        s.write((line + "\r\n").encode("ascii"))
        return fut

    def stop(self) -> None:
        self._stopped.set()
        for t in self._threads:
            t.join(2)
        if self.recorder:
            self.recorder.close(stats={n: vars(s) for n, s in self.stats().items()})
        self.q.put(_END)


# --- Replay --------------------------------------------------------------------------------
def _session_streams(path: str, cfg: BoxConfig) -> dict:
    """File -> (device, stream) for all known ports."""
    out = {}
    for name, dev in cfg.devices.items():
        for p in dev.ports():
            f = os.path.join(path, f"{p.stream}.log")
            if os.path.exists(f):
                out[f] = (name, p.stream)
    return out


def _merged_lines(path: str, cfg: BoxConfig):
    """All lines of the recording ordered by rx_mono_ns (stable within each file)."""
    streams = _session_streams(path, cfg)

    def rows(i, f, dev, stream):          # separate function: binds dev/stream per file
        for n, (rx_mono, rx_real, line) in enumerate(read_log(f)):
            yield rx_mono, i, n, rx_real, dev, stream, line

    iters = [rows(i, f, dev, stream)
             for i, (f, (dev, stream)) in enumerate(sorted(streams.items()))]
    for rx_mono, _, _, rx_real, dev, stream, line in heapq.merge(*iters):
        yield rx_mono, rx_real, dev, stream, line


def load_session_config(path: str) -> BoxConfig:
    return config_from_text(read_session(path)["config_files"])


def _processors(cfg, fixed=None) -> dict:
    return {n: DeviceProcessor(d, cfg, fixed_fits=None if fixed is None else fixed.get(n, {}))
            for n, d in cfg.devices.items()}


def compute_refit(path: str, cfg: BoxConfig) -> dict:
    procs = _processors(cfg)
    for rx_mono, rx_real, dev, stream, line in _merged_lines(path, cfg):
        procs[dev].feed(rx_mono, rx_real, stream, line)
    return {n: p.clock.final_fits() for n, p in procs.items()}


def replay_all(path: str, refit: bool = False, cfg: BoxConfig | None = None) -> list:
    """Process a whole recording synchronously (tests, export)."""
    cfg = cfg or load_session_config(path)
    procs = _processors(cfg, compute_refit(path, cfg) if refit else None)
    out = []
    for rx_mono, rx_real, dev, stream, line in _merged_lines(path, cfg):
        out.extend(procs[dev].feed(rx_mono, rx_real, stream, line))
    return out


class ReplayBox(_Base):
    """Replays a recording through the same processing as live operation."""

    def __init__(self, path: str, speed: float = 1.0, refit: bool = False,
                 cfg: BoxConfig | None = None):
        super().__init__(cfg or load_session_config(path))
        self.path = path
        self.speed = speed
        fixed = compute_refit(path, self.cfg) if refit else None
        self.procs = _processors(self.cfg, fixed)
        self._thread = threading.Thread(target=self._run, name="replay", daemon=True)
        self._thread.start()

    def _run(self):
        t0_wall = time.monotonic()
        t0_rx = None
        for rx_mono, rx_real, dev, stream, line in _merged_lines(self.path, self.cfg):
            if self._stopped.is_set():
                break
            if self.speed > 0:
                t0_rx = rx_mono if t0_rx is None else t0_rx
                delay = (rx_mono - t0_rx) / 1e9 / self.speed - (time.monotonic() - t0_wall)
                if delay > 0:
                    time.sleep(delay)
            for m in self.procs[dev].feed(rx_mono, rx_real, stream, line):
                self.q.put(m)
        self._stopped.set()
        self.q.put(_END)

    def send(self, device: str, verb: str, *args):
        raise NotImplementedError("replay: no commands")

    def stop(self) -> None:
        self._stopped.set()
