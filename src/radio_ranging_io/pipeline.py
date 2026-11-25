"""Per-device processing: raw line (with receive time) -> measurements.

Pure and deterministic: the only inputs are the raw lines and markers from the recording
(`rx_mono_ns`, `rx_real_ns`, text). The same class runs live and in replay, so both produce
identical output field by field.

Markers (in the recording as a line `# radio_ranging_io <event> ...`):
  open      port opened -> new clock-mapping epoch; the first `settle_s` seconds are not
            evaluated (the ST-LINK still delivers old, buffered lines)
  close     port closed or device gone
  no_data   no line for `no_data_s` seconds since opening (hint: unplug and replug the board)
"""
from __future__ import annotations

import logging

from . import semtech
from .clock import ClockMapper
from .config import BoxConfig, DeviceConfig
from .parsers import ParseError, Parsed
from .parsers import ble as ble_parser
from .parsers import lora as lora_parser
from .types import (AnchorSighting, Baro, CommandReply, DeviceStatus, DeviceStats, ImuSample,
                    NeighborList, Range, RangeExchange, RangeStatus, RemoteBaro, StationReply,
                    StationStatus, SyncState, Tech)

log = logging.getLogger("radio_ranging_io")

MARKER = "# radio_ranging_io "

_STATUS = {"OK": RangeStatus.OK, "INVALID": RangeStatus.INVALID, "TIMEOUT": RangeStatus.TIMEOUT,
           "FAIL": RangeStatus.FAIL, "NO_IRQ": RangeStatus.NO_IRQ,
           "UNKNOWN_IRQ": RangeStatus.UNKNOWN_IRQ}


def is_marker(line: str) -> bool:
    return line.startswith(MARKER)


def make_marker(event: str, detail: str = "") -> str:
    return f"{MARKER}{event} {detail}".rstrip()


class BootTracker:
    """Restarts of remote devices (LoRa stations, BLE tags) from the uptime they report.

    The start time is estimated as receive time minus uptime. A restart moves it later, even
    when the device was out of reach in between and its uptime has meanwhile grown beyond the
    last value seen. A change of the device id (uid) also counts. The smallest estimate since
    the last restart is kept (uptime is rounded down, so estimates scatter later); `slack_s`
    covers rounding and reporting delay, `ppm` the rate between device and host clock.
    """

    def __init__(self, slack_s: float, ppm: float = 100.0):
        self.slack_s = slack_s
        self.ppm = ppm
        self.last: dict = {}     # key -> [uid, boot_s, t_ref_s]

    def see(self, key, uptime_s, rx_mono_ns: int, uid=None) -> tuple[bool, float | None]:
        """Returns (restarted, boot time on the host monotonic clock in s)."""
        if uptime_s is None:
            return False, None
        t = rx_mono_ns / 1e9
        boot = t - uptime_s
        last = self.last.get(key)
        if last is None:
            self.last[key] = [uid, boot, t]
            return False, boot
        luid, lboot, tref = last
        slack = self.slack_s + self.ppm * 1e-6 * (t - tref)
        if (uid is not None and luid is not None and uid != luid) or boot > lboot + slack:
            self.last[key] = [uid, boot, t]
            return True, boot
        if boot < lboot:
            last[1], last[2] = boot, t
        if uid is not None:
            last[0] = uid
        return False, min(boot, lboot)


# tag telemetry v3: uptime in whole minutes, u16, saturates
TAG_UPTIME_MAX_S = 65535 * 60


class DeviceProcessor:
    def __init__(self, dev: DeviceConfig, cfg: BoxConfig, fixed_fits: dict | None = None,
                 on_clock=None):
        self.dev = dev
        self.cfg = cfg
        self.name = dev.name
        self.on_clock = on_clock
        if dev.type == "ble_board":
            self.kind = "ble_board"
            self._parse = ble_parser.BleParser().parse
        elif dev.format == "v0":
            self.kind = "lora_v0"
            self._parse = lora_parser.V0Parser().parse
        else:
            self.kind = "lora_v1"
            self._parse = lora_parser.parse_v1
        c = cfg.clock
        window_s, bin_s = c.params(self.kind)
        self.clock = ClockMapper(window_s, bin_s, c.min_bins, c.threshold_us[self.kind],
                                 fixed=fixed_fits)
        self.stats = DeviceStats()
        self.baud = {p.stream: p.baud for p in dev.ports()}
        self.parse_streams = {p.stream for p in dev.ports() if p.parse}
        self.last_seq: int | None = None
        self.last_uptime: float | None = None
        self.last_clock_t: int | None = None
        self.settle_until: int | None = None
        self.had_points = False
        # state before the last close: detects a restart while the device was disconnected
        self.before_close: dict | None = None
        self.warned_node = False
        self.sites = cfg.anchor_site_ids()
        # BLE v13: line-loss accounting via n_lines in $CSS
        self.last_n_lines: int | None = None
        self.lines_since_css = 0
        self.warned_info: set = set()
        # restarts of LoRa stations ($LRM, uptime in s) and BLE tags ($CSA, whole minutes,
        # telemetry refreshed every 10 s)
        self.station_boot = BootTracker(slack_s=3.0)
        self.tag_boot = BootTracker(slack_s=90.0)
        self._restarted_now = False

    # --- input -----------------------------------------------------------------------------
    def feed(self, rx_mono: int, rx_real: int, stream: str, line: str) -> list:
        if is_marker(line):
            return self._marker(rx_mono, rx_real, stream, line[len(MARKER):].split(" ", 1))
        if stream not in self.parse_streams:
            return []
        if self.settle_until is not None and rx_mono < self.settle_until:
            self.stats.skipped_startup += 1
            return []
        self.stats.lines += 1
        self.lines_since_css += 1
        try:
            p = self._parse(line)
        except ParseError as e:
            if e.reason == "checksum":
                self.stats.bad_checksum += 1
            elif e.reason == "unknown":
                self.stats.unknown_type += 1
                if e.seq is not None:
                    # valid frame of a newer line type: it still counts for the line counter
                    out = self._restart_out(Parsed("?", e.seq), rx_mono, rx_real)
                    self.stats.measurements += len(out)
                    return out
            else:
                self.stats.bad_format += 1
            return []
        if p is None:
            self.stats.text_lines += 1
            if "messages dropped" in line:
                try:
                    self.stats.log_dropped += int(line.split("---")[1].split()[0])
                except (IndexError, ValueError):
                    self.stats.log_dropped += 1
            return []
        self.stats.by_type[p.typ] = self.stats.by_type.get(p.typ, 0) + 1
        out = self._restart_out(p, rx_mono, rx_real)
        restarted = self._restarted_now
        if p.clock_t_us is not None:
            tx_ns = int((len(line.encode("utf-8", "replace")) + 1) * 10 / self.baud[stream] * 1e9)
            fit = self.clock.add_point(p.clock_t_us, rx_mono - tx_ns)
            self.had_points = True
            self.last_clock_t = max(self.last_clock_t or p.clock_t_us, p.clock_t_us)
            if fit is not None and self.on_clock:
                st = self.clock.status()
                self.on_clock({"device": self.name, "epoch": st.epoch, "rx_mono_ns": rx_mono,
                               "offset_ns": st.offset_ns, "drift_ppm": st.drift_ppm,
                               "residual_us": st.residual_us, "n_points": st.n_points,
                               "ok": st.ok, "real_minus_mono_ns": rx_real - rx_mono})
        m = self._build(p, rx_mono, rx_real, restarted)
        if m is not None:
            out.append(m)
        self.stats.measurements += len(out)
        return out

    def _restart_out(self, p: Parsed, rx_mono, rx_real) -> list:
        """Line counter / restart check; returns [DeviceStatus(restarted)] on a restart (not
        for status lines, which carry the flag themselves)."""
        self._restarted_now = self._check_restart(p)
        if not self._restarted_now:
            return []
        self.stats.restarts += 1
        self._new_epoch()
        if p.typ in ("LRS", "CSS"):
            return []
        return [self._status(rx_mono, rx_real, p.seq, "restarted", restarted=True)]

    def _marker(self, rx_mono, rx_real, stream, parts) -> list:
        event = parts[0]
        detail = parts[1] if len(parts) > 1 else ""
        if stream not in self.parse_streams:
            return []
        if event == "open":
            last = {"seq": self.last_seq, "uptime": self.last_uptime, "clock_t": self.last_clock_t}
            self.before_close = last if any(v is not None for v in last.values()) else None
            if self.had_points:
                self._new_epoch()
            self.settle_until = rx_mono + int(self.cfg.settle_s * 1e9)
            self.last_seq = None
            self.last_n_lines = None
            return [self._status(rx_mono, rx_real, None, "connected", info={"port": detail})]
        if event == "close":
            self.stats.reconnects += 1
            return [self._status(rx_mono, rx_real, None, "disconnected", info={"reason": detail})]
        if event == "no_data":
            log.warning("%s: no lines since opening - unplug and replug the board "
                        "(ST-LINK virtual COM port may be stuck)", self.name)
            return [self._status(rx_mono, rx_real, None, "no_data",
                                 info={"hint": "unplug and replug the board"})]
        return []

    def _new_epoch(self):
        self.clock.new_epoch()
        self.had_points = False
        self.last_clock_t = None
        self.last_uptime = None
        self.last_n_lines = None

    def _check_restart(self, p: Parsed) -> bool:
        restart = self._restart_since_close(p)
        if p.seq is not None:
            if self.last_seq is not None:
                if p.seq < self.last_seq:
                    restart = True
                elif p.seq > self.last_seq + 1:
                    self.stats.seq_gaps += 1
                    self.stats.seq_lost += p.seq - self.last_seq - 1
            self.last_seq = p.seq
        up = p.f.get("uptime_s") if p.typ in ("LRS", "CSS") else None
        if up is not None:
            if self.last_uptime is not None and up + 1 < self.last_uptime:
                restart = True
            self.last_uptime = up
        if (p.clock_t_us is not None and self.last_clock_t is not None
                and p.clock_t_us < self.last_clock_t - 1_000_000):
            restart = True
        return restart

    def _restart_since_close(self, p: Parsed) -> bool:
        """Compare the first lines after reopening with the state before closing: a smaller
        sequence number, uptime or device time means the device restarted while disconnected."""
        bc = self.before_close
        if bc is None:
            return False
        restart = False
        up = p.f.get("uptime_s") if p.typ in ("LRS", "CSS") else None
        for key, now, slack in (("seq", p.seq, 0), ("uptime", up, 1),
                                ("clock_t", p.clock_t_us, 1_000_000)):
            if now is None or bc[key] is None:
                continue
            if now + slack < bc[key]:
                restart = True
            bc[key] = None
        if restart or all(v is None for v in bc.values()):
            self.before_close = None
        return restart

    # --- measurement types -------------------------------------------------------------------
    def _common(self, meas_t_us, seq, rx_mono, rx_real) -> dict:
        if meas_t_us is None:
            t_mono, ok = None, False
        else:
            t_mono, ok = self.clock.map(meas_t_us)
        t_utc = None if t_mono is None else t_mono + (rx_real - rx_mono)
        return dict(t_utc_ns=t_utc, t_mono_ns=t_mono, device=self.name, dev_t_us=meas_t_us,
                    seq=seq, clock_ok=ok, rx_mono_ns=rx_mono)

    def _rx_common(self, seq, rx_mono, rx_real) -> dict:
        """Lines without device time (status, replies): use the receive time."""
        return dict(t_utc_ns=rx_real, t_mono_ns=rx_mono, device=self.name, dev_t_us=None,
                    seq=seq, clock_ok=False, rx_mono_ns=rx_mono)

    def _count_lost(self, n_lines: int | None) -> None:
        """BLE v13: delta n_lines between two $CSS = lines sent since the previous one (incl.)."""
        received, self.lines_since_css = self.lines_since_css, 0
        if n_lines is None:
            return
        if self.last_n_lines is not None and n_lines > self.last_n_lines:
            lost = (n_lines - self.last_n_lines) - received
            if lost > 0:
                self.stats.lines_lost += lost
        self.last_n_lines = n_lines

    def _check_info(self, f: dict) -> None:
        """BLE v13 $CSI: warn once per device if the configuration does not suit measurements."""
        for key, bad, text in (("median", f["median"] not in (None, 1),
                                f"median window {f['median']} (raw measurements need 1)"),
                               ("imu", f["imu"] == "FAIL", "IMU not responding")):
            if bad and key not in self.warned_info:
                self.warned_info.add(key)
                log.warning("%s: %s (dev_id %s)", self.name, text, f["dev_id"])

    @staticmethod
    def _boot_utc(boot_s, rx_mono, rx_real):
        """Host-monotonic start time (s) to UTC ns, with the offset of this line."""
        return None if boot_s is None else int(boot_s * 1e9) + (rx_real - rx_mono)

    def _status(self, rx_mono, rx_real, seq, state, restarted=False, info=None) -> DeviceStatus:
        return DeviceStatus(**self._rx_common(seq, rx_mono, rx_real), state=state, uptime_s=None,
                            fw=None, reboots=None, reset_hex=None, restarted=restarted,
                            info=info or {})

    def _site(self, sid: str) -> str | None:
        return sid if sid in self.sites else None

    def _build(self, p: Parsed, rx_mono, rx_real, restarted):
        f, t = p.f, p.typ
        if t in ("LRS", "CSS", "ACK", "NAK", "CSP", "CSA", "CSI"):
            # LRS and (from BLE v13) CSS/CSA carry device time; otherwise use the receive time
            if t in ("LRS", "CSS", "CSA") and f.get("t_us") is not None:
                c = self._common(f["t_us"], p.seq, rx_mono, rx_real)
            else:
                c = self._rx_common(p.seq, rx_mono, rx_real)
        else:
            c = self._common(p.meas_t_us, p.seq, rx_mono, rx_real)

        if t == "LRX":
            raw, rr = f["raw"], f["rrssi"]
            d = None if raw is None else semtech.raw_to_m(raw)
            corr = None if d is None or rr is None else d + semtech.level_corr(rr)
            aid = f"lora:{f['node']}"
            return RangeExchange(**c, anchor_id=aid, site_id=self._site(aid), meas=f["meas"],
                                 k=f["k"], f_mhz=f["f_mhz"], status=_STATUS[f["status"]],
                                 raw=raw, rrssi=rr, dist_m=d, corr_m=corr, dt_us=f["dt_us"])
        if t == "LRR":
            aid = f"lora:{f['node']}"
            poly = f["dist_poly"]
            off, sigma = self.cfg.calibration.lora_offset(self.dev.node, f["node"])
            rng = None if poly is None else poly - (off or 0.0)
            return Range(**c, tech=Tech.LORA, anchor_id=aid, site_id=self._site(aid), ap=None,
                         status=_STATUS[f["status"]], range_m=rng, range_raw_m=poly,
                         sigma_m=sigma,
                         dists={"raw": f["dist_raw"], "corr": f["dist_corr"], "poly": poly},
                         quality={"n_ok": f["n_ok"], "n_ex": f["n_ex"], "n_ch": f["n_ch"],
                                  "iqr_m": f["iqr"], "rrssi": f["rrssi"], "dur_us": f["dur_us"],
                                  "meas": f["meas"], "code": f["code"], "cal_offset_m": off})
        if t == "LRB":
            return Baro(**c, pressure_pa=f["press_pa"], temp_c=f["temp_c"],
                        status=(f["status"] or "").lower())
        if t == "LRY":
            sid = f"lora:{f['from']}"
            ok = f["baro_status"] == 0
            return RemoteBaro(**c, source_id=sid, site_id=self._site(sid),
                              pressure_pa=f["press_pa"] if ok else None,
                              temp_c=f["temp_c"] if ok else None,
                              rssi_dbm=f["rssi_dbm"], snr_db=f["snr_db"])
        if t == "LRE":
            return SyncState(**c, frame=f["frame"], root=None, hops=None, parent=None,
                             reason="sync_tx_" + (f["status"] or "").lower(),
                             active_stations=None, net_off_us=None)
        if t == "LRT":
            return SyncState(**c, frame=f["frame"], root=f["root"], hops=f["hops"],
                             parent=f["parent"], reason=f["reason"], active_stations=None,
                             net_off_us=f["net_off_us"])
        if t == "LRA":
            return SyncState(**c, frame=f["frame"], root=None, hops=None, parent=None,
                             reason="stations_blind" if f["blind"] else "stations",
                             active_stations=f["active"], net_off_us=None)
        if t == "LRP":
            return StationReply(**c, node=f["node"], n_answers=f["n"], rssi_dbm=f["rssi_dbm"],
                                snr_db=f["snr_db"], fei_hz=f["fei_hz"],
                                aborted=bool(f["aborted"]))
        if t == "LRN":
            return NeighborList(**c, frame=f["frame"], source_id=f"lora:{f['from']}",
                                parent=f["parent"], stations=f["stations"],
                                vehicles=f["vehicles"])
        if t == "LRM":
            node = f["from"]
            sid = f"lora:{node}"
            st_restart, boot = self.station_boot.see(node, f["uptime_s"], rx_mono, f["uid"])
            return StationStatus(**c, frame=f["frame"], source_id=sid, site_id=self._site(sid),
                                 requested_by=f["req_by"], uid=f["uid"], uptime_s=f["uptime_s"],
                                 reset_hex=f["reset_hex"], fw=f["fw"], root=f["root"],
                                 hops=f["hops"], parent=f["parent"], drift_ppm=f["drift_ppm"],
                                 sync_ok=f["sync_ok"], sync_late=f["sync_late"],
                                 answered=f["answered"], rates=f["rates"],
                                 rssi_dbm=f["rssi_dbm"], snr_db=f["snr_db"],
                                 boot_utc_ns=self._boot_utc(boot, rx_mono, rx_real),
                                 restarted=st_restart)
        if t == "LRS":
            info = {k: f[k] for k in ("role", "node", "tx_dbm", "start_mhz", "n_ch", "windows",
                                      "synced", "root", "hops", "parent", "net_off_us")}
            if self.dev.node is not None and f["node"] != self.dev.node:
                info["node_mismatch"] = True
                if not self.warned_node:
                    log.warning("%s: firmware reports node %s, box.yaml expects %s",
                                self.name, f["node"], self.dev.node)
                    self.warned_node = True
            return DeviceStatus(**c, state="synced" if f["synced"] else "unsynced",
                                uptime_s=f["uptime_s"], fw=f["fw"], reboots=f["reboots"],
                                reset_hex=f["reset_hex"], restarted=restarted, info=info)
        if t == "IMU":
            return ImuSample(**c, acc=f["acc"], gyro=f["gyro"], temp_c=f["temp_c"], raw=f["raw"])
        if t == "CSR":
            aid = f["anchor_id"]
            site = (f"{f['site_installation']}/{f['site_anchor']}"
                    if f["site_installation"] is not None and f["site_anchor"] is not None
                    else None)
            pbr = f["dist_pbr"]
            off, sigma = self.cfg.calibration.ble_offset(aid, f["ap"])
            dists = {"pbr": pbr, "rtt": f["dist_rtt"], "ps": f["dist_ps"], "best": f["dist_best"]}
            if all(v is None for v in dists.values()) or f["q"] == 0:
                status = RangeStatus.INVALID
            else:
                status = RangeStatus.OK
            return Range(**c, tech=Tech.BLE_CS, anchor_id=aid, site_id=site, ap=f["ap"],
                         status=status, range_m=None if pbr is None else pbr - (off or 0.0),
                         range_raw_m=pbr, sigma_m=sigma, dists=dists,
                         quality={k: f[k] for k in ("q", "n_rtt", "rssi_dbm", "nadm",
                                                    "tone_hi_pct", "n_ch", "bit_err", "proc")}
                         | {"cal_offset_m": off})
        if t == "CSS":
            self._count_lost(f["n_lines"])
            info = {"n_conn": f["n_conn"]}
            # v13: IMU counters, cmd_drop (None for v12 or without IMU)
            info |= {k: f[k] for k in ("n_lines", "imu_out", "imu_resync", "imu_full",
                                         "imu_nocap", "cmd_drop") if f[k] is not None}
            return DeviceStatus(**c, state=(f["state"] or "").lower(), uptime_s=f["uptime_s"],
                                fw=f["fw"], reboots=f["reboots"], reset_hex=f["reset_hex"],
                                restarted=restarted, info=info)
        if t == "CSI":
            self._check_info(f)
            return DeviceStatus(**c, state="info", uptime_s=None, fw=f["fw"], reboots=None,
                                reset_hex=None, restarted=False, info=dict(f))
        if t == "CSA":
            site = (f"{f['site_installation']}/{f['site_anchor']}"
                    if f["site_installation"] is not None and f["site_anchor"] is not None
                    else None)
            up = f["uptime_s"]
            if up is not None and up >= TAG_UPTIME_MAX_S:
                up = None
            tag_restart, boot = self.tag_boot.see(f["anchor_id"], up, rx_mono)
            return AnchorSighting(**c, anchor_id=f["anchor_id"], rssi_dbm=f["rssi_dbm"],
                                  vbatt_mv=f["vbatt_mv"], site_id=site, uptime_s=up,
                                  reboots=f["reboots"], reset_hex=f["reset_hex"],
                                  boot_utc_ns=self._boot_utc(boot, rx_mono, rx_real),
                                  restarted=tag_restart)
        if t in ("ACK", "NAK"):
            return CommandReply(**c, kind=t.lower(), cmd_seq=f["cmd_seq"], text=f["text"])
        if t == "CSP":
            return CommandReply(**c, kind="params", cmd_seq=None, text=None, params=f["params"])
        return None
