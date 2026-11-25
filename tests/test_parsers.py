import math

import pytest

from radio_ranging_io import semtech
from radio_ranging_io.framing import frame
from radio_ranging_io.parsers import ParseError
from radio_ranging_io.parsers.ble import BleParser
from radio_ranging_io.parsers.lora import V0Parser, parse_v1
from radio_ranging_io.pipeline import DeviceProcessor, make_marker
from radio_ranging_io.types import (AnchorSighting, Baro, CommandReply, DeviceStatus, ImuSample,
                                  Range, RangeExchange, RangeStatus, RemoteBaro, StationReply,
                                  SyncState, Tech)

# Lines recorded from real hardware (LoRa mobile node 48 ranging against station 1)
REAL = """\
$LRS,1,7624,629219929,629,1.0.0,F,48,7,2450,10,4,,00000005,1,1,1,1,2135859019*05
$LRX,1,7625,629227337,1,603,0,2450,OK,-237,104,3306,*57
$LRX,1,7626,629232187,1,603,1,2404,OK,-209,106,2845,*5B
$LRX,1,7627,629237191,1,603,2,2438,OK,-236,103,2846,*5E
$LRX,1,7628,629242195,1,603,3,2472,OK,-453,85,2847,*63
$LRX,1,7629,629247196,1,603,4,2426,OK,27,84,2845,*7B
$LRX,1,7630,629252200,1,603,5,2460,OK,-417,103,2846,*5F
$LRX,1,7631,629257202,1,603,6,2414,OK,-145,101,2846,*59
$LRX,1,7632,629262205,1,603,7,2448,OK,-277,105,2846,*55
$LRX,1,7633,629267206,1,603,8,2402,OK,-166,104,2843,*54
$LRX,1,7634,629272212,1,603,9,2436,OK,-230,103,2846,*56
$LRR,1,7635,629224027,1,603,OK,10,10,10,48979,-5.25,2.11,2.81,2.57,103.0,*76
$LRY,1,7636,630144904,2766,1,S,1,0,0,0,96936.5,24.58,-45.0,12.5,-49,408,1,2135858970*29
$LRB,1,7637,630219368,OK,96949.55,24.06,*49
""".splitlines()

# Error cases in the firmware output format (firmware 1.0.0), checksums computed here
SYN = [frame(x) for x in (
    "LRX,1,10,1000000,2,7,0,2450,TIMEOUT,,,3400,",
    "LRR,1,11,996500,2,7,TIMEOUT,0,1,10,3500,,,,,,",
    "LRX,1,12,,3,8,0,2450,NO_IRQ,,,,",
    "LRX,1,13,,3,8,1,2404,FAIL,,,,-2",
    "LRR,1,14,1100000,3,8,FAIL,0,2,10,5200,,,,,,-2",
    "LRR,1,15,1200000,1,9,INVALID,4,10,10,48000,-5.00,2.40,3.10,25.00,99.0,",
    "LRB,1,16,1300000,NOT_READY,,,",
    "LRY,1,17,1400000,99,6,S,1,1,0,1,,,-80.0,3.0,12,400,0,5",
    "LRT,1,18,1500000,100,wurzel_weg,48,0,,0",
    "LRA,1,19,1600000,100,1/4,4,2,1",
    "LRE,1,20,1700000,100,LATE,,1200,",
    "LRP,1,21,1800000,3,9,-50.5,10.2,-1234,1",
)]


def feed_all(proc, lines, t0=10**12, dt=10**6):
    out = []
    for i, line in enumerate(lines):
        out += proc.feed(t0 + i * dt, t0 + 10**15 + i * dt, proc.dev.ports()[0].stream, line)
    return out


def test_lora_v1_real_lines(cfg):
    p = DeviceProcessor(cfg.devices["lora0"], cfg)
    out = feed_all(p, REAL)
    assert p.stats.bad_checksum == 0 and p.stats.bad_format == 0 and p.stats.seq_gaps == 0
    st = [m for m in out if isinstance(m, DeviceStatus)][0]
    assert st.fw == "1.0.0" and st.info["node"] == 48 and st.info["tx_dbm"] == 7
    ex = [m for m in out if isinstance(m, RangeExchange)]
    assert len(ex) == 10 and {m.meas for m in ex} == {603}
    assert ex[0].dev_t_us == 629227337 and ex[0].f_mhz == 2450 and ex[0].raw == -237
    assert math.isclose(ex[0].dist_m, -237 * 150 / (4.096 * 1625))
    r = [m for m in out if isinstance(m, Range)][0]
    assert r.tech is Tech.LORA and r.anchor_id == "lora:1" and r.site_id == "lora:1"
    assert r.status is RangeStatus.OK and r.dev_t_us == 629224027 + 48979 // 2
    assert r.range_raw_m == 2.81 and math.isclose(r.range_m, 2.81 - 0.5) and r.sigma_m == 0.4
    assert r.quality["n_ok"] == 10 and r.quality["meas"] == 603
    rb = [m for m in out if isinstance(m, RemoteBaro)][0]
    assert rb.source_id == "lora:1" and rb.pressure_pa == 96936.5
    b = [m for m in out if isinstance(m, Baro)][0]
    assert b.pressure_pa == 96949.55 and b.status == "ok"


def test_lora_firmware_cross_check():
    """Medians of the ten $LRX must reproduce the firmware's values in $LRR."""
    ex = [parse_v1(x).f for x in REAL if x.startswith("$LRX")]
    rr = parse_v1([x for x in REAL if x.startswith("$LRR")][0]).f
    d = [semtech.raw_to_m(e["raw"]) for e in ex]
    c = [x + semtech.level_corr(e["rrssi"]) for x, e in zip(d, ex)]
    assert round(semtech.median(d), 2) == rr["dist_raw"]
    assert round(semtech.median(c), 2) == rr["dist_corr"]
    assert round(semtech.poly(semtech.median(c)), 2) == rr["dist_poly"]


def test_lora_v1_error_cases(cfg):
    p = DeviceProcessor(cfg.devices["lora0"], cfg)
    out = feed_all(p, SYN)
    assert p.stats.bad_checksum == 0 and p.stats.bad_format == 0
    ex = [m for m in out if isinstance(m, RangeExchange)]
    assert [m.status for m in ex] == [RangeStatus.TIMEOUT, RangeStatus.NO_IRQ, RangeStatus.FAIL]
    assert ex[0].dev_t_us == 1000000 and ex[0].raw is None and ex[0].dist_m is None
    assert ex[1].dev_t_us is None and ex[1].t_mono_ns is None and ex[1].t_utc_ns is None
    rs = [m for m in out if isinstance(m, Range)]
    assert [m.status for m in rs] == [RangeStatus.TIMEOUT, RangeStatus.FAIL, RangeStatus.INVALID]
    assert rs[0].range_m is None and rs[1].quality["code"] == -2
    assert rs[2].range_raw_m == 3.10 and rs[2].range_m is not None    # INVALID: values are kept
    assert [m for m in out if isinstance(m, Baro)][0].pressure_pa is None
    rb = [m for m in out if isinstance(m, RemoteBaro)][0]
    assert rb.pressure_pa is None and rb.site_id is None and rb.rssi_dbm == -80.0
    sy = [m for m in out if isinstance(m, SyncState)]
    assert sy[0].reason == "wurzel_weg" and sy[0].parent is None and sy[0].root == 48
    assert sy[1].active_stations == (1, 4) and sy[1].reason == "stations_blind"
    assert sy[2].reason == "sync_tx_late"
    sr = [m for m in out if isinstance(m, StationReply)][0]
    assert sr.node == 3 and sr.aborted and sr.fei_hz == -1234


def test_lora_seq_gap_restart_and_errors(cfg):
    p = DeviceProcessor(cfg.devices["lora0"], cfg)
    lines = [frame("LRB,1,0,1000000,OK,1.00,2.00,"), frame("LRB,1,1,2000000,OK,1.00,2.00,"),
             frame("LRB,1,5,3000000,OK,1.00,2.00,"),                   # 3 lines lost
             "$LRB,1,6,4000000,OK,1.00,2.00,*00",                      # bad checksum
             frame("LRB,1,7,4000000,OK"),                              # bad format
             frame("LRQ,1,8,1"),                                       # unknown
             "[LORA] Text", "--- 3 messages dropped ---",
             frame("LRB,1,0,1000,OK,1.00,2.00,")]                      # restart
    out = feed_all(p, lines)
    s = p.stats
    # the unknown line still carries its counter: the two broken lines before it are a gap too
    assert (s.seq_gaps, s.seq_lost, s.bad_checksum, s.bad_format, s.unknown_type) == (2, 5, 1, 1, 1)
    assert s.text_lines == 2 and s.log_dropped == 3 and s.restarts == 1
    assert any(isinstance(m, DeviceStatus) and m.restarted for m in out)
    assert p.clock.epoch == 1


def test_open_marker_settle(cfg_dir):
    import dataclasses
    from radio_ranging_io.config import load_config
    cfg = dataclasses.replace(load_config(str(cfg_dir / "box.yaml")), settle_s=1.0)
    p = DeviceProcessor(cfg.devices["lora0"], cfg)
    t0 = 10**12
    out = p.feed(t0, t0, "lora0", make_marker("open", "/dev/x"))
    assert out[0].state == "connected"
    assert p.feed(t0 + 5 * 10**8, t0, "lora0", frame("LRB,1,3,1,OK,1.00,2.00,")) == []
    assert p.stats.skipped_startup == 1
    assert len(p.feed(t0 + 2 * 10**9, t0, "lora0", frame("LRB,1,9,2,OK,1.00,2.00,"))) == 1
    out = p.feed(t0 + 3 * 10**9, t0, "lora0", make_marker("no_data", "/dev/x"))
    assert out[0].state == "no_data"


def test_lora_v0_lines():
    v = V0Parser()
    a = v.parse("[RNGX] node=1 i=0 f=2450 raw=-237 dist=-5.34 rrssi=104 corr=2.11 dt=3306")
    b = v.parse("[RNG] role=M node=1 t=5000 n=10/10 dur=48979us dist_raw=-5.25m "
                "dist_corr=2.11m dist_poly=2.81m dist_cal=2.81m iqr=2.57m rrssi=103")
    assert a.typ == "LRX" and b.typ == "LRR" and a.f["meas"] == b.f["meas"]
    assert b.meas_t_us == 5_000_000 - 48979 // 2 and b.f["dist_poly"] == 2.81
    c = v.parse("[SYN] t=6000 rahmen=12 von=1 rolle=S wurzel=1 stufe=0 alter=0 p=0.0Pa "
                "temp=24.58C rssi=-45 snr=12.5 korr=-49us lese=408us folge")
    assert c.typ == "LRY" and c.f["press_pa"] is None and c.f["follow"] == 1
    d = v.parse("[TAKT] t=7000 rahmen=13 wurzel=1 stufe=1 eltern=- grund=start")
    assert d.f["parent"] is None
    e = v.parse("[STA] t=8000 rahmen=14 aktiv=1,4 neu=4 weg=- blind")
    assert e.f["active"] == (1, 4) and e.f["blind"] == 1
    w = v.parse("[BARO] t=4294967000 press=96.9kPa temp=24C")
    w2 = v.parse("[BARO] t=100 press=96.9kPa temp=24C")             # 32-bit ms wrap-around
    assert w2.meas_t_us == (100 + 2 ** 32) * 1000 > w.meas_t_us


BLE_LINES = [
    ("$CSR,ANC1_A,1.234,1.310,35*20", "v0"),
    ("$CSR,02:00:00:00:00:01,3.810,13.440,4,5.470,3.810,1,0*7A", "v2"),
    ("$CSR,02:00:00:00:00:01,3.810,,4,5.470,3.810,1,0*66", "v2 empty"),
    ("$CSR,02:00:00:00:00:01,3.810,13.440,4,5.470,3.810,1,0,-62,,96,72,0*45", "v5"),
    ("$CSR,02:00:00:00:00:04,18.612,,0,19.004,18.612,1,1,-88,3,41,58,7*51", "v5 nadm"),
    ("$CSR,02:00:00:00:00:01,3.810,13.440,4,5.470,3.810,1,0,,,,,*56", "v5 empty"),
    ("$CSR,02:00:00:00:00:01,3.810,13.440,4,5.470,3.810,1,0,-62,,96,72,0,412839,1174*43", "v6"),
    ("$CSR,02:00:00:00:00:01,3.810,13.440,4,5.470,3.810,1,0,-62,,96,72,0,412839,1174,1,3*41",
     "v8"),
    ("$CSR,02:00:00:00:00:01,3.810,13.440,4,5.470,3.810,1,0,-62,,96,72,0,412839,1174,,*43",
     "v8 empty"),
]


@pytest.mark.parametrize("line, what", BLE_LINES)
def test_ble_csr_versions(line, what):
    p = BleParser().parse(line)
    assert p.typ == "CSR" and p.f["anchor_id"]
    if what == "v2 empty":
        assert p.f["dist_rtt"] is None
    if what.startswith("v6") or what.startswith("v8"):
        assert p.meas_t_us == 412839000 and p.f["proc"] == 1174
    if what == "v8":
        assert (p.f["site_installation"], p.f["site_anchor"]) == (1, 3)
    if what in ("v0", "v2"):
        assert p.meas_t_us is None


def _ble_cfg(tmp_path):
    from radio_ranging_io.config import load_config
    (tmp_path / "box.yaml").write_text(
        "box_id: b\nsettle_s: 0\ndevices:\n  ble0: {type: ble_board, port: /x, log_port: /y}\n"
        "files: {calibration: calibration.yaml}\n")
    (tmp_path / "calibration.yaml").write_text(
        "ble:\n  - {anchor_id: '02:00:00:00:00:01', ap: 0, offset_m: 0.25}\n")
    return load_config(str(tmp_path / "box.yaml"))


def test_ble_pipeline(tmp_path):
    cfg = _ble_cfg(tmp_path)
    p = DeviceProcessor(cfg.devices["ble0"], cfg)
    lines = [
        frame("IMU,1000000,4096,0,-4096,1000,0,-1000,512"),
        BLE_LINES[7][0],
        frame("CSS,SEEK,1,30,dev,0,08"),
        frame("CSA,02:00:00:00:00:01,-60,2950,100,0,08,2,1,3"),
        frame("ACK,5,STANDBY"), frame("NAK,6,RANGE"), frame("CSP,lease_s,20,rssi_min,-90"),
        frame("CSS,SEEK,1,2,dev,1,02"),                            # restart: uptime drops
    ]
    out = feed_all(p, lines)
    assert p.stats.bad_checksum == 0 and p.stats.bad_format == 0
    imu = [m for m in out if isinstance(m, ImuSample)][0]
    assert math.isclose(imu.acc[0], 4096 * 0.244e-3 * 9.80665)
    assert math.isclose(imu.gyro[2], -1000 * 17.5e-3 * math.pi / 180)
    assert imu.temp_c == 27.0 and imu.dev_t_us == 1000000
    r = [m for m in out if isinstance(m, Range)][0]
    assert r.tech is Tech.BLE_CS and r.site_id == "1/3" and r.ap == 0
    assert math.isclose(r.range_m, 3.810 - 0.25) and r.dists["rtt"] == 13.44
    assert r.quality["nadm"] is None and r.quality["proc"] == 1174
    a = [m for m in out if isinstance(m, AnchorSighting)][0]
    assert a.vbatt_mv == 2950 and a.site_id == "1/3"
    cr = [m for m in out if isinstance(m, CommandReply)]
    assert [c.kind for c in cr] == ["ack", "nak", "params"]
    assert cr[0].cmd_seq == 5 and cr[2].params == {"lease_s": "20", "rssi_min": "-90"}
    st = [m for m in out if isinstance(m, DeviceStatus)]
    assert st[0].state == "seek" and not st[0].restarted and st[1].restarted
    # log port is not parsed
    assert p.feed(1, 1, "ble0-log", "anything") == []


def test_ble_bad_lines():
    bp = BleParser()
    with pytest.raises(ParseError):
        bp.parse(frame("IMU,1,2,3"))
    with pytest.raises(ParseError):
        bp.parse("$CSR,02:00:00:00:00:01,3.810,13.440,4*00")


# Lines recorded from real hardware: timeout on channel 9 with 9/10 measured, start after
# reset (unsynced, reset_hex 1 = pin), new root and timing adopted, station list
REAL_MORE = [
    "$LRX,1,8204,672896823,1,648,9,2436,TIMEOUT,,,2925,*22",
    "$LRR,1,8205,672848559,1,648,OK,9,10,10,48319,-6.27,1.17,1.83,1.53,103.0,*45",
    "$LRS,1,0,508971,0,1.0.0,F,48,7,2450,10,4,,00000001,0,48,0,,0*39",
    "$LRT,1,1,1763129,4381,neue_wurzel,1,1,1,4379241125*2F",
    "$LRT,1,2,1763325,4381,start,1,1,1,4379241125*05",
    "$LRA,1,16,2894470,4382,1,1,,0*60",
]


def test_lora_v1_real_error_and_sync_lines(cfg):
    p = DeviceProcessor(cfg.devices["lora0"], cfg)
    out = feed_all(p, REAL_MORE)
    assert p.stats.bad_checksum == 0 and p.stats.bad_format == 0
    ex = [m for m in out if isinstance(m, RangeExchange)][0]
    assert ex.status is RangeStatus.TIMEOUT and ex.dev_t_us == 672896823 and ex.raw is None
    r = [m for m in out if isinstance(m, Range)][0]
    assert r.quality["n_ok"] == 9 and r.quality["n_ex"] == 10 and r.status is RangeStatus.OK
    st = [m for m in out if isinstance(m, DeviceStatus)]
    assert any(m.state == "unsynced" and m.reset_hex == "00000001" for m in st)
    sy = [m for m in out if isinstance(m, SyncState)]
    assert [m.reason for m in sy] == ["neue_wurzel", "start", "stations"]
    assert sy[0].net_off_us == 4379241125 and sy[2].active_stations == (1,)


def _session_feed(proc, chunks):
    """Several opens in a row: per chunk an open marker, 2 s wait (settle), lines, close."""
    out, t = [], 10**12
    st = proc.dev.ports()[0].stream
    for lines in chunks:
        out += proc.feed(t, t + 10**15, st, make_marker("open", "/dev/x"))
        t += 2 * 10**9
        for line in lines:
            out += proc.feed(t, t + 10**15, st, line)
            t += 10**6
        out += proc.feed(t, t + 10**15, st, make_marker("close", "gone"))
        t += 10**9
    return out


def test_restart_while_unplugged_is_detected(cfg):
    """Device restarts while unplugged: sequence number is smaller after reopening."""
    p = DeviceProcessor(cfg.devices["lora0"], cfg)
    out = _session_feed(p, [REAL, REAL])
    assert p.stats.restarts == 1 and p.stats.reconnects == 2
    assert any(isinstance(m, DeviceStatus) and m.restarted for m in out)


def test_reopen_without_restart_is_not_a_restart(cfg):
    """Port briefly gone, device keeps running: sequence number continues higher, no restart."""
    p = DeviceProcessor(cfg.devices["lora0"], cfg)
    k = len(REAL) // 2
    _session_feed(p, [REAL[:k], REAL[k:]])
    assert p.stats.restarts == 0 and p.stats.reconnects == 2


def test_ble_imu_time_falls_on_restart_not_unwrapped():
    """$IMU t_us is 64 bit: smaller after a restart, not a 32-bit wrap-around."""
    bp = BleParser()
    a = bp.parse(frame("IMU,3130454499,1,2,3,4,5,6,7"))
    b = bp.parse(frame("IMU,274963,1,2,3,4,5,6,7"))
    assert a.clock_t_us == 3130454499 and b.clock_t_us == 274963
