"""STM32 NUCLEO board with SX1280 LoRa shield, ranging firmware (see docs/PROTOCOL.md).

v1: framed lines `$LR?,1,<seq>,...*XX` (current output format). New line types may appear
within version 1; they are counted as unknown and keep the line counter. A shell prompt
(`lora> `) or echo may precede a line: parsing starts at the first `$LR`.
v0: legacy text format `[RNG] ...` for older recordings (ms time `t`, no checksum).
"""
from __future__ import annotations

import re

from .. import framing
from ..framing import opt_float, opt_int
from . import ParseError, Parsed

FIELDS_V1 = {
    "LRX": "t_us node meas k f_mhz status raw rrssi dt_us code",
    "LRR": "t_us node meas status n_ok n_ex n_ch dur_us dist_raw dist_corr dist_poly iqr rrssi code",
    "LRB": "t_us status press_pa temp_c code",
    "LRY": "t_us frame from role root hops age baro_status press_pa temp_c rssi_dbm snr_db "
           "corr_us read_us follow net_off_us",
    "LRE": "t_us frame status dur_us prep_us code",
    "LRT": "t_us frame reason root hops parent net_off_us",
    "LRA": "t_us frame active new lost blind",
    "LRP": "t_us node n rssi_dbm snr_db fei_hz aborted",
    "LRS": "t_us uptime_s fw role node tx_dbm start_mhz n_ch windows reboots reset_hex synced "
           "root hops parent net_off_us",
    "LRN": "t_us frame from parent stations vehicles",
    "LRM": "t_us frame from req_by uid uptime_s reset_hex fw root hops parent drift_ppm "
           "sync_ok sync_late answered rates rssi_dbm snr_db",
}
FIELDS_V1 = {k: v.split() for k, v in FIELDS_V1.items()}

INTS = {"t_us", "node", "meas", "k", "f_mhz", "raw", "rrssi_i", "dt_us", "code", "n_ok", "n_ex",
        "n_ch", "dur_us", "frame", "from", "root", "hops", "age", "baro_status", "corr_us",
        "read_us", "follow", "net_off_us", "prep_us", "parent", "n", "fei_hz", "aborted",
        "uptime_s", "tx_dbm", "start_mhz", "windows", "reboots", "synced", "blind", "req_by",
        "sync_ok", "sync_late", "answered"}
FLOATS = {"dist_raw", "dist_corr", "dist_poly", "iqr", "press_pa", "temp_c", "rssi_dbm", "snr_db",
          "drift_ppm"}


def _station_list(s: str | None) -> tuple[int, ...]:
    return tuple(int(x) for x in s.split("/")) if s else ()


def _rates(s: str | None) -> dict:
    """`1:98/3:40` -> {1: 98, 3: 40} (reception rate in % per neighbour station)."""
    out = {}
    for item in (s.split("/") if s else ()):
        node, _, pct = item.partition(":")
        out[int(node)] = int(pct)
    return out


def parse_v1(line: str) -> Parsed | None:
    """Parse one v1 line; None for text lines. Raises ParseError."""
    i = line.find("$LR")
    if i > 0:              # shell prompt or echo in front of the line
        line = line[i:]
    try:
        parts = framing.split(line)
    except framing.FrameError as e:
        raise ParseError(e.reason) from None
    if parts is None:
        return None
    typ = parts[0]
    names = FIELDS_V1.get(typ)
    if names is None:
        try:
            seq = int(parts[2]) if len(parts) > 2 and parts[1] == "1" else None
        except ValueError:
            seq = None
        raise ParseError("unknown", typ, seq=seq)
    if len(parts) != 3 + len(names):
        raise ParseError("format", f"{typ}: {len(parts) - 3} fields instead of {len(names)}")
    try:
        if int(parts[1]) != 1:
            raise ParseError("format", f"version {parts[1]}")
        seq = int(parts[2])
        f = {}
        for n, v in zip(names, parts[3:]):
            if n in ("rrssi",):
                f[n] = opt_float(v) if typ == "LRR" else opt_int(v)
            elif n in INTS:
                f[n] = opt_int(v)
            elif n in FLOATS:
                f[n] = opt_float(v)
            else:
                f[n] = v if v != "" else None
    except ValueError as e:
        raise ParseError("format", str(e)) from None
    if typ == "LRA":
        for k in ("active", "new", "lost"):
            f[k] = _station_list(f[k])
    if typ == "LRN":
        f["stations"] = _station_list(f["stations"])
        f["vehicles"] = _station_list(f["vehicles"])
    if typ == "LRM":
        try:
            f["rates"] = _rates(f["rates"])
        except ValueError as e:
            raise ParseError("format", f"LRM rates: {e}") from None
    t = f["t_us"]
    if typ == "LRR":
        meas_t = None if t is None else t + (f["dur_us"] or 0) // 2
        return Parsed(typ, seq, None, meas_t, f)       # line is only sent after the measurement
    return Parsed(typ, seq, t, t, f)


# --- v0 ------------------------------------------------------------------------------------
_KV = re.compile(r"(\w+)=(\S+)")
_NUM = re.compile(r"^-?\d+(?:\.\d+)?")


def _num(s: str | None) -> float | None:
    if s is None:
        return None
    m = _NUM.match(s)
    return float(m.group(0)) if m else None


class V0Parser:
    """Legacy text format. `t` (ms, uint32) is unwrapped; measurement numbers are counted."""

    def __init__(self):
        self.last_t: int | None = None
        self.wraps = 0
        self.meas = 0
        self.rngx_open = False

    def _t_us(self, t_ms: int) -> int:
        if self.last_t is not None and t_ms < self.last_t and self.last_t - t_ms > 2 ** 31:
            self.wraps += 1
        self.last_t = t_ms
        return (t_ms + self.wraps * 2 ** 32) * 1000

    def parse(self, line: str) -> Parsed | None:
        line = line.strip()
        if not line.startswith("["):
            return None
        tag = line[1:line.find("]")] if "]" in line else ""
        kv = dict(_KV.findall(line))
        flags = line.split()
        try:
            t_us = self._t_us(int(kv["t"])) if "t" in kv else None
        except ValueError:
            raise ParseError("format", "t") from None
        if tag == "RNGX":
            k = int(kv.get("i", 0))
            if k == 0 or not self.rngx_open:
                self.meas += 1
                self.rngx_open = True
            f = {"node": int(kv["node"]), "meas": self.meas, "k": k,
                 "f_mhz": int(_num(kv.get("f")) or 0) or None, "status": kv.get("status", "OK"),
                 "raw": int(kv["raw"]) if "raw" in kv else None,
                 "rrssi": int(kv["rrssi"]) if "rrssi" in kv else None,
                 "dt_us": int(_num(kv.get("dt")) or 0) if "dt" in kv else None, "code": None,
                 "t_us": None}
            return Parsed("LRX", None, None, None, f)
        if tag == "RNG" and kv.get("role") == "M":
            if not self.rngx_open:
                self.meas += 1
            self.rngx_open = False
            n_ok = n_ch = None
            if "n" in kv and "/" in kv["n"]:
                n_ok, n_ch = (int(x) for x in kv["n"].split("/"))
            dur = int(_num(kv.get("dur")) or 0) if "dur" in kv else None
            status = kv.get("status", "OK")
            f = {"t_us": t_us, "node": int(kv["node"]), "meas": self.meas, "status": status,
                 "n_ok": n_ok if n_ok is not None else (0 if status != "OK" else None),
                 "n_ex": None, "n_ch": n_ch, "dur_us": dur,
                 "dist_raw": _num(kv.get("dist_raw")), "dist_corr": _num(kv.get("dist_corr")),
                 "dist_poly": _num(kv.get("dist_poly")), "iqr": _num(kv.get("iqr")),
                 "rrssi": _num(kv.get("rrssi")), "code": int(kv["code"]) if "code" in kv else None}
            # t is after the end of the measurement: midpoint ~ t - dur/2
            meas_t = None if t_us is None else t_us - (dur or 0) // 2
            return Parsed("LRR", None, t_us, meas_t, f)
        if tag == "RNG" and kv.get("role") == "S":
            f = {"t_us": t_us, "node": int(kv["node"]), "n": int(kv["n"]) if "n" in kv else None,
                 "rssi_dbm": _num(kv.get("rssi")), "snr_db": _num(kv.get("snr")),
                 "fei_hz": int(_num(kv.get("fei")) or 0) if "fei" in kv else None,
                 "aborted": 1 if "abbruch" in flags else 0}
            return Parsed("LRP", None, t_us, t_us, f)
        if tag == "BARO":
            if "press" in kv:
                f = {"t_us": t_us, "status": "OK", "press_pa": _num(kv["press"]) * 1000.0,
                     "temp_c": _num(kv.get("temp")), "code": None}
            elif "status" in kv:
                f = {"t_us": t_us, "status": kv["status"], "press_pa": None, "temp_c": None,
                     "code": int(kv["code"]) if "code" in kv else None}
            else:
                return None
            return Parsed("LRB", None, t_us, t_us, f)
        if tag == "SYN" and "von" in kv:
            p = _num(kv.get("p"))
            f = {"t_us": t_us, "frame": int(kv["rahmen"]), "from": int(kv["von"]),
                 "role": kv.get("rolle"), "root": int(kv["wurzel"]), "hops": int(kv["stufe"]),
                 "age": int(kv.get("alter", 0)), "baro_status": 0 if p else 1,
                 "press_pa": p or None, "temp_c": _num(kv.get("temp")) if p else None,
                 "rssi_dbm": _num(kv.get("rssi")), "snr_db": _num(kv.get("snr")),
                 "corr_us": int(_num(kv.get("korr")) or 0), "read_us": None,
                 "follow": 1 if "folge" in flags else 0, "net_off_us": None}
            return Parsed("LRY", None, t_us, t_us, f)
        if tag == "TAKT" and "grund" in kv:
            el = kv.get("eltern")
            f = {"t_us": t_us, "frame": int(kv["rahmen"]), "reason": kv["grund"],
                 "root": int(kv["wurzel"]), "hops": int(kv["stufe"]),
                 "parent": None if el in (None, "-") else int(el), "net_off_us": None}
            return Parsed("LRT", None, t_us, t_us, f)
        if tag == "STA":
            def lst(k):
                v = kv.get(k)
                return () if v in (None, "-") else tuple(int(x) for x in v.split(","))
            f = {"t_us": t_us, "frame": int(kv["rahmen"]), "active": lst("aktiv"),
                 "new": lst("neu"), "lost": lst("weg"), "blind": 1 if "blind" in flags else 0}
            return Parsed("LRA", None, t_us, t_us, f)
        return None
