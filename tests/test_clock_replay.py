import dataclasses
import os
import random
import threading
import time

from radio_ranging_io import sim
from radio_ranging_io.box import Box, ReplayBox, replay_all
from radio_ranging_io.clock import ClockMapper
from radio_ranging_io.config import load_config
from radio_ranging_io.export import export
from radio_ranging_io.parsers.lora import parse_v1
from radio_ranging_io.types import ImuSample, Range, RangeExchange

from .conftest import BOX_LORA


def test_clock_quartz_drift():
    """30 ppm, exponential jitter 0-5 ms (like the BLE IMU): drift +-1 ppm, residual < 0.2 ms."""
    rng = random.Random(3)
    cm = ClockMapper(threshold_us=500)
    clk = sim.SimClock(-50.0, 30.0)
    errs = []
    for i in range(600 * 208):
        t = i / 208
        dev = clk.dev_us(t)
        rx = t + min(rng.expovariate(1 / 0.001), 0.005)
        cm.add_point(dev, int(rx * 1e9))
        if i > 120 * 208 and i % 1000 == 0:
            tm, ok = cm.map(dev)
            errs.append(abs(tm / 1e9 - t))
    st = cm.status()
    assert abs(st.drift_ppm - 30) < 1, st
    assert st.residual_us < 200 and st.ok
    assert max(errs) < 0.001          # residual after removing the shortest transfer delay


def test_clock_lora_v0_like():
    """-600 ppm, ms resolution, jitter up to 25 ms: residual < 20 ms."""
    rng = random.Random(4)
    cm = ClockMapper(threshold_us=20000)
    clk = sim.SimClock(-10.0, -600.0, resolution_us=1000)
    for i in range(600 * 3):
        t = i / 3
        cm.add_point(clk.dev_us(t), int((t + rng.uniform(0, 0.025)) * 1e9))
    st = cm.status()
    assert st.residual_us < 20000 and st.ok and abs(st.drift_ppm + 600) < 30


def test_clock_new_epoch_and_realtime_jump(cfg, tmp_path):
    lines = sim.lora_v1(120, restart_at_s=60)
    path = sim.write_session(str(tmp_path / "s"), BOX_LORA, {"lora0": lines},
                             extra_files={"anchors.yaml": "anchors: []\n",
                                          "calibration.yaml": "{}\n"})
    ms = replay_all(path)
    from radio_ranging_io.types import DeviceStatus
    assert any(isinstance(m, DeviceStatus) and m.restarted for m in ms)
    # a jump of the system time (CLOCK_REALTIME) does not change t_mono_ns, only t_utc_ns
    log = os.path.join(path, "lora0.log")
    rows = open(log).read().splitlines()
    jumped = []
    for i, r in enumerate(rows):
        mono, real, rest = r.split(" ", 2)
        if i > len(rows) // 2:
            real = str(int(real) + 3600 * 10**9)
        jumped.append(f"{mono} {real} {rest}")
    open(log, "w").write("\n".join(jumped) + "\n")
    ms2 = replay_all(path)
    assert [m.t_mono_ns for m in ms] == [m.t_mono_ns for m in ms2]
    assert ms[-1].t_utc_ns + 3600 * 10**9 == ms2[-1].t_utc_ns


def _sim_session(tmp_path, seconds=300):
    lines = sim.lora_v1(seconds)
    return sim.write_session(str(tmp_path / "s"), BOX_LORA, {"lora0": lines},
                             extra_files={"anchors.yaml": "anchors: []\n",
                                          "calibration.yaml": "{}\n"})


def test_replay_deterministic_and_replaybox_same(tmp_path):
    path = _sim_session(tmp_path)
    a = replay_all(path)
    b = replay_all(path)
    assert a == b and len(a) > 3000
    rb = ReplayBox(path, speed=0)
    c = list(rb.measurements(timeout=0.2))
    assert c == a
    ranges = [m for m in a if isinstance(m, Range)]
    late = ranges[len(ranges) // 2:]
    assert all(m.clock_ok for m in late)
    # measurement time vs. true time: the vehicle measures at t = frame + 0.09 s + dur/2
    errs = [abs((m.t_mono_ns - 10**12) / 1e9 - (m.quality["meas"] + 0.09 + 0.0245)) for m in late]
    assert max(errs) < 0.03
    refit = replay_all(path, refit=True)
    assert len(refit) == len(a)


def test_export_csv(tmp_path):
    path = _sim_session(tmp_path, 30)
    w = export(path, fmt="csv")
    assert {"range", "exchange", "baro", "remote_baro", "status", "sync"} <= set(w)
    head = open(w["range"][0]).readline().strip().split(",")
    for col in ("t_utc_ns", "t_mono_ns", "anchor_id", "status", "range_m", "dist_poly",
                "q_n_ok", "q_iqr_m"):
        assert col in head


def test_live_equals_replay_over_pty(tmp_path):
    """End to end: device on a pseudo-terminal, Box reads live; replaying the recording must
    yield the same result field by field for each device."""
    lines = sim.lora_v1(40)
    dev = sim.PtyDevice(lines, speed=8.0).start()
    try:
        d = tmp_path / "cfg"
        d.mkdir()
        (d / "box.yaml").write_text(
            f"box_id: t\nsettle_s: 0.2\nno_data_s: 30\ndevices:\n  lora0: {{type: lora_nucleo, "
            f"port: {dev.port}, baud: 115200, node: 48}}\n")
        box = Box.from_config(str(d / "box.yaml"))
        box.start(record_dir=str(tmp_path / "rec"))
        live = []
        th = threading.Thread(target=lambda: live.extend(box.measurements(timeout=0.2)))
        th.start()
        # Do not wait a fixed time (too short under load): first until the device has written
        # all lines, then until the box reads nothing new.
        dev.thread.join(60)
        assert not dev.thread.is_alive()
        last, t_end = -1, time.monotonic() + 15
        while time.monotonic() < t_end:
            n = box.stats()["lora0"].lines
            if n == last:
                break
            last = n
            time.sleep(0.5)
        box.stop()
        th.join(5)
        assert not th.is_alive()
    finally:
        dev.close()
    assert sum(isinstance(m, RangeExchange) for m in live) > 100
    rep = replay_all(box.session_dir)
    assert [m for m in live if m.device == "lora0"] == [m for m in rep if m.device == "lora0"]
    s = box.stats()["lora0"]
    assert s.bad_checksum == 0 and s.seq_gaps == 0


def test_device_unplugged_and_no_data(tmp_path):
    """Device disappears: DeviceStatus disconnected, no crash. Silent port: no_data."""
    from radio_ranging_io.types import DeviceStatus
    lines = sim.lora_v1(10)
    dev = sim.PtyDevice(lines, speed=10.0).start()
    quiet = sim.PtyDevice([], speed=1.0)
    d = tmp_path / "cfg"
    d.mkdir()
    (d / "box.yaml").write_text(
        f"box_id: t\nsettle_s: 0\nno_data_s: 0.5\ndevices:\n"
        f"  lora0: {{type: lora_nucleo, port: {dev.port}, node: 48}}\n"
        f"  lora1: {{type: lora_nucleo, port: {quiet.port}, node: 49}}\n")
    box = Box.from_config(str(d / "box.yaml"))
    box.start(record_dir=str(tmp_path / "rec"))
    out = []
    th = threading.Thread(target=lambda: out.extend(box.measurements(timeout=0.2)))
    th.start()
    time.sleep(1.5)
    dev.close()                       # "unplug"
    time.sleep(1.5)
    box.stop()
    th.join(5)
    quiet.close()
    st = [(m.device, m.state) for m in out if isinstance(m, DeviceStatus)]
    assert ("lora0", "disconnected") in st and ("lora1", "no_data") in st
    rep = replay_all(box.session_dir)
    assert [m for m in out if m.device == "lora0"] == [m for m in rep if m.device == "lora0"]


def test_send_command_ack_over_pty(tmp_path):
    """box.send to the BLE board: $CMD goes out, $ACK with the same seq resolves the Future."""
    import os as _os
    from radio_ranging_io.framing import frame, split
    dev = sim.PtyDevice([])
    stop = threading.Event()

    def responder():                       # acts as the board: acknowledges every $CMD
        buf = b""
        while not stop.is_set():
            try:
                buf += _os.read(dev.master, 256)
            except OSError:
                return
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                parts = split(raw.decode().strip())
                if parts and parts[0] == "CMD":
                    _os.write(dev.master, (frame(f"ACK,{parts[1]},{parts[2]}") + "\r\n").encode())

    th = threading.Thread(target=responder, daemon=True)
    th.start()
    d = tmp_path / "cfg"
    d.mkdir()
    (d / "box.yaml").write_text(f"box_id: t\nsettle_s: 0\ndevices:\n"
                                f"  ble0: {{type: ble_board, port: {dev.port}}}\n")
    box = Box.from_config(str(d / "box.yaml"))
    box.start(record_dir=str(tmp_path / "rec"))
    out = []
    reader = threading.Thread(target=lambda: out.extend(box.measurements(timeout=0.2)))
    reader.start()
    time.sleep(0.5)
    r = box.send("ble0", "PING").result(timeout=3)
    r2 = box.send("ble0", "SET", "lease_s", 20).result(timeout=3)
    box.stop()
    reader.join(5)
    stop.set()
    dev.close()
    # Since BLE v13 the box sends `INFO` itself after opening; the sequence numbers of PING
    # and SET depend on when the timer fires, so only the matching is checked.
    assert r.kind == "ack" and r.text == "PING" and r2.text == "SET"
    assert r2.cmd_seq > r.cmd_seq
    tx = open(_os.path.join(box.session_dir, "tx.log")).read()
    assert f"$CMD,{r.cmd_seq},PING*" in tx and f"$CMD,{r2.cmd_seq},SET,lease_s,20*" in tx
    assert ",INFO*" in tx


def test_replug_reopens(tmp_path):
    """Device gone and back again (a symlink like /dev/rrio-lora points to a new device)."""
    from radio_ranging_io.types import DeviceStatus
    link = tmp_path / "rrio-lora"
    dev1 = sim.PtyDevice(sim.lora_v1(30), speed=10.0).start()
    link.symlink_to(dev1.port)
    d = tmp_path / "cfg"
    d.mkdir()
    (d / "box.yaml").write_text(f"box_id: t\nsettle_s: 0\ndevices:\n"
                                f"  lora0: {{type: lora_nucleo, port: {link}, node: 48}}\n")
    box = Box.from_config(str(d / "box.yaml"))
    box.start(record_dir=str(tmp_path / "rec"))
    out = []
    th = threading.Thread(target=lambda: out.extend(box.measurements(timeout=0.2)))
    th.start()
    time.sleep(1.0)
    dev1.close()                                   # unplug
    time.sleep(0.5)
    dev2 = sim.PtyDevice(sim.lora_v1(30, seed=7), speed=10.0).start()
    link.unlink()
    link.symlink_to(dev2.port)                     # plug in again
    time.sleep(2.5)
    box.stop()
    th.join(5)
    dev2.close()
    st = [m.state for m in out if isinstance(m, DeviceStatus) and m.state in
          ("connected", "disconnected")]
    assert st[:3] == ["connected", "disconnected", "connected"]
    assert box.stats()["lora0"].reconnects >= 1
    assert box.stats()["lora0"].restarts == 1        # new device starts at seq 0
    n_after = sum(1 for m in out if m.rx_mono_ns > 0 and type(m).__name__ == "RangeExchange")
    assert n_after > 0
    rep = replay_all(box.session_dir)
    assert [m for m in out if m.device == "lora0"] == [m for m in rep if m.device == "lora0"]


def test_export_parquet_all_columns(tmp_path):
    import pytest
    pq = pytest.importorskip("pyarrow.parquet")
    path = _sim_session(tmp_path, 30)
    w = export(path, fmt="parquet")
    t = pq.read_table(w["status"][0])
    assert {"info_port", "fw", "info_node", "info_tx_dbm"} <= set(t.column_names)
