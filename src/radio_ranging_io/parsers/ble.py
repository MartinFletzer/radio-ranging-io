"""BLE channel-sounding board, initiator firmware (see docs/PROTOCOL.md).

`$CSR` in all versions up to v8 (fields only appended, at least 5), `$IMU` (v12), `$CSS`,
`$CSA`, `$ACK`/`$NAK`/`$CSP`, and the v13 additions (`$CSS`/`$CSA` device time, `$CSI`).
"""
from __future__ import annotations

import math

from .. import framing
from ..framing import opt_float, opt_int
from . import ParseError, Parsed

ACC_SCALE = 0.244e-3 * 9.80665          # m/s^2 per LSB (+-8 g)
GYRO_SCALE = 17.5e-3 * math.pi / 180.0  # rad/s per LSB (+-500 deg/s)

CSR_FIELDS = ("anchor_id", "dist_pbr", "dist_rtt", "n_rtt", "dist_ps", "dist_best", "q", "ap",
              "rssi_dbm", "nadm", "tone_hi_pct", "n_ch", "bit_err", "dev_t_ms", "proc",
              "site_installation", "site_anchor")
CSR_FLOATS = {"dist_pbr", "dist_rtt", "dist_ps", "dist_best"}


class BleParser:
    def __init__(self):
        # $IMU t_us is 64 bit (firmware `%llu`): do not unwrap. A smaller value means the
        # device restarted, not a wrap-around (observed on hardware: unwrapping shifted all
        # times after a restart by 2^32 us = 71.6 min).
        # v13: $CSS t_us is a clock sample point only as long as no $IMU arrives; the two
        # sources have a fixed offset to each other and must not go into one filter.
        self.imu_seen = False

    def parse(self, line: str) -> Parsed | None:
        try:
            parts = framing.split(line)
        except framing.FrameError as e:
            raise ParseError(e.reason) from None
        if parts is None:
            return None
        typ, rest = parts[0], parts[1:]
        try:
            if typ == "IMU":
                if len(rest) != 8:
                    raise ParseError("format", f"IMU: {len(rest)} fields")
                v = [int(x) for x in rest]
                self.imu_seen = True
                t = v[0]
                f = {"raw": tuple(v[1:]),
                     "acc": tuple(x * ACC_SCALE for x in v[1:4]),
                     "gyro": tuple(x * GYRO_SCALE for x in v[4:7]),
                     "temp_c": 25.0 + v[7] / 256.0}
                return Parsed("IMU", None, t, t, f)
            if typ == "CSR":
                if len(rest) < 4:
                    raise ParseError("format", "CSR: fewer than 5 fields")
                f = {}
                for i, name in enumerate(CSR_FIELDS):
                    s = rest[i] if i < len(rest) else ""
                    if name == "anchor_id":
                        f[name] = s
                    elif name in CSR_FLOATS:
                        f[name] = opt_float(s)
                    else:
                        f[name] = opt_int(s)
                f["version_fields"] = len(rest)
                t = f["dev_t_ms"]
                t_us = None if t is None else t * 1000
                # $CSR arrives several 100 ms late: not a sample point for the clock mapping
                return Parsed("CSR", None, None, t_us, f)
            if typ == "CSS":
                if len(rest) < 4:
                    raise ParseError("format", "CSS")
                g = lambda i: rest[i] if i < len(rest) else ""
                f = {"state": rest[0], "n_conn": opt_int(rest[1]), "uptime_s": opt_float(rest[2]),
                     "fw": rest[3] or None,
                     "reboots": opt_int(rest[4]) if len(rest) > 4 else None,
                     "reset_hex": (rest[5] or None) if len(rest) > 5 else None,
                     # v13: clock, line counter, IMU health
                     "t_us": opt_int(g(6)), "n_lines": opt_int(g(7)),
                     "imu_out": opt_int(g(8)), "imu_resync": opt_int(g(9)),
                     "imu_full": opt_int(g(10)), "imu_nocap": opt_int(g(11)),
                     "cmd_drop": opt_int(g(12))}
                t = f["t_us"]
                clock = None if (t is None or self.imu_seen) else t
                return Parsed("CSS", None, clock, t, f)
            if typ == "CSA":
                if len(rest) < 2:
                    raise ParseError("format", "CSA")
                g = lambda i: rest[i] if i < len(rest) else ""
                f = {"anchor_id": rest[0], "rssi_dbm": opt_int(g(1)), "vbatt_mv": opt_int(g(2)),
                     "uptime_s": opt_int(g(3)), "reboots": opt_int(g(4)),
                     "reset_hex": g(5) or None, "tele_ver": opt_int(g(6)),
                     "site_installation": opt_int(g(7)), "site_anchor": opt_int(g(8)),
                     "t_us": opt_int(g(9))}   # v13: device time of the scan report
                return Parsed("CSA", None, None, f["t_us"], f)
            if typ == "CSI":   # v13: device self-description
                g = lambda i: rest[i] if i < len(rest) else ""
                f = {"iface": opt_int(g(0)), "fw": g(1) or None, "board": g(2) or None,
                     "dev_id": g(3) or None, "mode": g(4) or None, "median": opt_int(g(5)),
                     "max_conn": opt_int(g(6)), "ant_paths": opt_int(g(7)),
                     "imu": g(8) or None, "imu_odr_hz": opt_int(g(9)),
                     "imu_fs_g": opt_int(g(10)), "imu_fs_dps": opt_int(g(11)),
                     "baud": opt_int(g(12))}
                return Parsed("CSI", None, None, None, f)
            if typ in ("ACK", "NAK"):
                if len(rest) < 2:
                    raise ParseError("format", typ)
                return Parsed(typ, None, None, None, {"cmd_seq": opt_int(rest[0]),
                                                      "text": ",".join(rest[1:])})
            if typ == "CSP":
                if len(rest) % 2:
                    raise ParseError("format", "CSP")
                params = {rest[i]: rest[i + 1] for i in range(0, len(rest), 2)}
                return Parsed("CSP", None, None, None, {"params": params})
        except ValueError as e:
            raise ParseError("format", str(e)) from None
        raise ParseError("unknown", typ)
