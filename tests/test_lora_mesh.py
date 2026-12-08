"""LoRa output with neighbour lists ($LRN), station status ($LRM) and the shell prompt.

Lines recorded from real hardware (vehicle 48, seven stations): only the mesh-related lines of
a few frames, renumbered consecutively; firmware versions replaced by neutral values,
checksums recomputed.
"""
from radio_ranging_io.framing import frame
from radio_ranging_io.parsers.lora import parse_v1
from radio_ranging_io.pipeline import DeviceProcessor
from radio_ranging_io.types import (DeviceStatus, NeighborList, RemoteBaro, StationStatus,
                                    SyncState)

from radio_ranging_io.export import flatten

from .test_parsers import feed_all

def _renumber(payloads, first=216472):
    out = []
    for i, x in enumerate(payloads):
        f = x.split(",")
        f[2] = str(first + i)
        out.append(frame(",".join(f)))
    return out


MESH = _renumber((
    "LRN,1,216472,5139653787,5112,2,1,1/3/4/5/6/7,48",
    "LRY,1,216473,5139662786,5112,7,S,1,1,1,0,99797.8,19.41,-69.0,13.5,6,419,0,-27649642",
    "LRN,1,216474,5139662786,5112,7,1,1/2/3/4/5/6,48",
    "LRY,1,216522,5140653789,5113,3,S,1,1,2,0,99796.5,19.87,-67.0,12.8,1,428,0,-27649640",
    "LRN,1,216523,5140653789,5113,3,1,1/2/4/5/6/7,48",
    "LRE,1,216524,5140685957,5113,OK,3850,520,",
    "LRN,1,216525,5140685957,5113,48,1,1/2/3/4/5/6/7,",
    "LRY,1,216571,5141653782,5114,4,S,1,1,3,0,99798.0,19.61,-61.0,12.8,6,428,0,-27649638",
    "LRN,1,216572,5141653782,5114,4,1,1/2/3/5/6/7,48",
    "LRM,1,216573,5141727701,5114,2,48,3b1da1e7,5111,0005,0000001+,1,1,1,-2.94,1022,0,3330,"
    "1:99/3:99/4:99/5:99/6:99/7:99,-62.0,12.8",
    "LRY,1,216619,5142662788,5115,5,S,1,1,4,0,99793.7,19.60,-66.0,12.3,-2,428,0,-27649636",
    "LRN,1,216620,5142662788,5115,5,1,1/2/3/4/6/7,48",
    "LRY,1,216667,5143653790,5116,1,S,1,0,0,0,99798.0,20.31,-69.0,12.0,-6,428,1,-27649640",
    "LRN,1,216668,5143653790,5116,1,,2/3/4/5/6/7,48",
))


def test_mesh_lines_no_gaps(cfg):
    p = DeviceProcessor(cfg.devices["lora0"], cfg)
    out = feed_all(p, MESH)
    s = p.stats
    assert (s.bad_checksum, s.bad_format, s.unknown_type, s.seq_gaps, s.restarts) == (0, 0, 0, 0, 0)
    nl = [m for m in out if isinstance(m, NeighborList)]
    assert len(nl) == 7
    assert nl[0].source_id == "lora:2" and nl[0].parent == 1
    assert nl[0].stations == (1, 3, 4, 5, 6, 7) and nl[0].vehicles == (48,)
    own = [m for m in nl if m.source_id == "lora:48"][0]          # own list after own sync
    assert own.stations == (1, 2, 3, 4, 5, 6, 7) and own.vehicles == ()
    root = nl[-1]
    assert root.source_id == "lora:1" and root.parent is None      # root: no parent
    assert all(m.dev_t_us is not None for m in nl)
    st = [m for m in out if isinstance(m, StationStatus)]
    assert len(st) == 1
    m = st[0]
    assert (m.source_id, m.requested_by, m.uid, m.uptime_s, m.reset_hex, m.fw) == \
        ("lora:2", 48, "3b1da1e7", 5111, "0005", "0000001+")
    assert (m.root, m.hops, m.parent, m.drift_ppm) == (1, 1, 1, -2.94)
    assert (m.sync_ok, m.sync_late, m.answered) == (1022, 0, 3330)
    assert m.rates == {1: 99, 3: 99, 4: 99, 5: 99, 6: 99, 7: 99}
    assert (m.rssi_dbm, m.snr_db, m.restarted) == (-62.0, 12.8, False)
    assert len([x for x in out if isinstance(x, RemoteBaro)]) == 5
    assert len([x for x in out if isinstance(x, SyncState)]) == 1


def test_export_rows_of_mesh_lines(cfg):
    """Export flattens the station rates with integer keys and the neighbour tuples."""
    out = feed_all(DeviceProcessor(cfg.devices["lora0"], cfg), MESH)
    st = flatten([m for m in out if isinstance(m, StationStatus)][0])
    assert st["rates_1"] == 99 and st["rates_7"] == 99 and "rates_2" not in st
    nl = flatten([m for m in out if isinstance(m, NeighborList)][0])
    assert nl["stations"] == "1/3/4/5/6/7" and nl["vehicles"] == "48"


def test_station_status_own_reply_and_station_restart(cfg):
    p = DeviceProcessor(cfg.devices["lora0"], cfg)
    lines = [
        frame("LRM,1,10,1000000,5,2,48,3b1da1e7,500,0005,0000001,1,1,1,0.50,10,0,20,,,"),
        frame("LRM,1,11,2000000,6,2,48,3b1da1e7,530,0005,0000001,1,1,1,0.50,11,0,21,1:50,-60.0,9.0"),
        frame("LRM,1,12,3000000,7,2,48,3b1da1e7,12,0001,0000001,1,1,1,0.50,1,0,0,,-60.0,9.0"),
        frame("LRM,1,13,4000000,8,2,48,ffffffff,40,0005,0000001,1,1,1,0.50,1,0,0,,-60.0,9.0"),
    ]
    out = [m for m in feed_all(p, lines) if isinstance(m, StationStatus)]
    assert out[0].rates == {} and out[0].rssi_dbm is None and out[0].snr_db is None
    assert [m.restarted for m in out] == [False, False, True, True]   # uptime fell; uid changed
    assert p.stats.restarts == 0                                       # the vehicle did not


def test_unknown_type_keeps_line_counter(cfg):
    """A newer line type inside version 1 is counted as unknown but is no gap; a smaller line
    counter in it is still a restart of the device."""
    p = DeviceProcessor(cfg.devices["lora0"], cfg)
    lines = [frame("LRB,1,0,1000000,OK,1.00,2.00,"), frame("LRZ,1,1,1500000,whatever"),
             frame("LRB,1,2,2000000,OK,1.00,2.00,"), frame("LRZ,1,0,100,whatever")]
    out = feed_all(p, lines)
    assert p.stats.unknown_type == 2 and p.stats.seq_gaps == 0
    assert p.stats.restarts == 1
    assert [m.restarted for m in out if isinstance(m, DeviceStatus)] == [True]


def test_shell_prompt_in_front_of_line(cfg):
    line = MESH[1]
    assert parse_v1("lora> " + line).typ == "LRY"
    assert parse_v1("lora> lora> " + line).seq == 216473
    p = DeviceProcessor(cfg.devices["lora0"], cfg)
    feed_all(p, [MESH[0], "lora> " + MESH[1], "lora> settings li" + MESH[2][:20]])
    assert p.stats.by_type == {"LRN": 1, "LRY": 1}
    assert p.stats.bad_format + p.stats.bad_checksum == 1   # torn line: dropped, not guessed
