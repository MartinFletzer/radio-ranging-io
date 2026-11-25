"""Restarts of LoRa stations and BLE tags from the uptime they report.

In the field the vehicle hears a station or tag only now and then. A restart while out of reach
must still show when the device is heard again, even if its uptime has meanwhile grown beyond
the last value seen.
"""
from radio_ranging_io.framing import frame
from radio_ranging_io.pipeline import TAG_UPTIME_MAX_S, BootTracker, DeviceProcessor
from radio_ranging_io.types import AnchorSighting, StationStatus

from .test_parsers import _ble_cfg

S = 10**9


def _feed_at(proc, timed_lines, t0=10**12):
    out = []
    for t_s, line in timed_lines:
        out += proc.feed(t0 + int(t_s * S), t0 + 10**15 + int(t_s * S),
                         proc.dev.ports()[0].stream, line)
    return out


def _lrm(seq, uid, uptime):
    return frame(f"LRM,1,{seq},{seq * 1000000},{seq},3,48,{uid},{uptime},0005,0000001,1,1,1,"
                 f"0.50,10,0,20,1:99,-60.0,9.0")


def test_station_restart_while_out_of_reach(cfg):
    p = DeviceProcessor(cfg.devices["lora0"], cfg)
    out = _feed_at(p, [
        (0, _lrm(1, "aaaa0001", 100)),
        (35, _lrm(2, "aaaa0001", 135)),      # normal: start time unchanged
        (600, _lrm(3, "aaaa0001", 450)),     # out of reach, restarted at 150 s: 450 > 135
        (3600, _lrm(4, "aaaa0001", 3450)),   # long gap, no restart
        (3700, _lrm(5, "bbbb0002", 9000)),   # other device under the same number
    ])
    st = [m for m in out if isinstance(m, StationStatus)]
    assert [m.restarted for m in st] == [False, False, True, False, True]
    t0 = 10**12 + 10**15
    assert st[0].boot_utc_ns == t0 - 100 * S
    assert st[2].boot_utc_ns == t0 + 150 * S


def test_tag_restart_and_saturation(tmp_path):
    cfg = _ble_cfg(tmp_path)
    p = DeviceProcessor(cfg.devices["ble0"], cfg)

    def csa(up, reboots=1, reset="02"):
        return frame(f"CSA,02:00:00:00:00:05,-66,3072,{up},{reboots},{reset},3,1,5,")

    sat = TAG_UPTIME_MAX_S
    out = _feed_at(p, [
        (0, csa(10200)), (42, csa(10200)), (65, csa(10260)),   # whole minutes: no restart
        (230, csa(0, 0, "00")),                                 # power cycle (real recording)
        (290, csa(60, 0, "00")),
        (900, csa(60, 0, "00")),        # watchdog reset while out of reach: start moved later
        (1000, csa(sat)), (5000, csa(sat)),                     # saturated: not evaluated
    ])
    a = [m for m in out if isinstance(m, AnchorSighting)]
    assert [m.restarted for m in a] == [False, False, False, True, False, True, False, False]
    assert (a[3].uptime_s, a[3].reboots, a[3].reset_hex) == (0, 0, "00")
    assert a[-1].uptime_s is None and a[-1].boot_utc_ns is None


def test_boot_tracker_tolerates_clock_rate():
    b = BootTracker(slack_s=3.0, ppm=100.0)
    assert b.see("x", 0, 0) == (False, 0.0)
    # device clock 50 ppm slow against the host: after 10 h the start seems 1.8 s later
    t = 36000
    up = int(t * (1 - 50e-6))
    assert b.see("x", up, t * S)[0] is False
    assert b.see("x", None, t * S) == (False, None)
