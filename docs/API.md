# API, clock mapping and recording format

Public interface of `radio_ranging_io`: measurement classes, `Box`, the recording format. The
device line formats are in [PROTOCOL.md](PROTOCOL.md).

## Principles

- Raw measurements: nothing is averaged or dropped; failed attempts and quality values are
  delivered too. For LoRa the firmware additionally provides the per-measurement medians
  (`Range`) next to the single exchanges (`RangeExchange`).
- Empty fields are `None`, never 0. SI units (m, Pa, m/s², rad/s, °C).
- Measurements arrive per device in arrival order, not globally sorted by measurement time.
  LoRa lines arrive up to ≈ 0.2 s, BLE distances up to ≈ 1 s after their measurement time. To
  sort across devices use `TimeOrderedMerger(delay_s=1.5)`.

## Common fields

| Field | Meaning |
|---|---|
| `t_utc_ns` | measurement time in UTC = `t_mono_ns` + (CLOCK_REALTIME − CLOCK_MONOTONIC when the line was received) |
| `t_mono_ns` | measurement time in the host's CLOCK_MONOTONIC (mapped device time) |
| `device` | device name from `box.yaml` |
| `dev_t_us` | measurement time in device time (µs) |
| `seq` | firmware line counter (LoRa), otherwise None |
| `clock_ok` | clock mapping has settled (residual below threshold) |
| `rx_mono_ns` | reception of the line (diagnostics) |

Measurement time per type: IMU = sample time; BLE `Range` = end of the procedure (`dev_t_ms`);
LoRa `Range` = **middle** of the measurement (`t_us + dur_us/2`); `RangeExchange` = interrupt of
the exchange; `Baro`/`RemoteBaro`/`SyncState` = time stamp of the line. Without device time
(`CommandReply`, library markers, BLE `DeviceStatus` from firmware before protocol 13):
reception time, `dev_t_us = None`. BLE `$CSS` and `$CSA` carry device time; `$CSS` is a clock
point **only while the device sends no `$IMU`** (with IMU, `$IMU` is the only clock point; the
two sources have a fixed offset and are not mixed). **Exception:** `RangeExchange` with status
`NO_IRQ`/`FAIL` has no time stamp (the firmware provides none): `dev_t_us`, `t_mono_ns`,
`t_utc_ns` = None; it is linked to its `Range` by `meas`.

## Measurement classes

| Class | Source | Fields |
|---|---|---|
| `ImuSample` | BLE `$IMU` | `acc` (m/s², sensor axes), `gyro` (rad/s), `temp_c`, `raw` (7 raw values) |
| `Range` | BLE `$CSR`, LoRa `$LRR` | `tech` (`ble_cs`/`lora`), `anchor_id` (BLE address or `lora:<n>`), `site_id` (BLE `<installation>/<anchor>`; LoRa `lora:<n>` if listed in `anchors.yaml`), `ap`, `status` (`ok`, `invalid`, `timeout`, `fail`, `no_irq`, `unknown_irq`), `range_m` (after calibration offset; BLE from PBR, LoRa from `dist_poly`, also for `invalid`), `range_raw_m`, `sigma_m`, `dists` (BLE `pbr/rtt/ps/best`, LoRa `raw/corr/poly`), `quality` (BLE `q, n_rtt, rssi_dbm, nadm, tone_hi_pct, n_ch, bit_err, proc`; LoRa `n_ok, n_ex, n_ch, iqr_m, rrssi, dur_us, meas, code`; both `cal_offset_m`) |
| `RangeExchange` | LoRa `$LRX` | `anchor_id`, `site_id`, `meas`, `k` (channel index), `f_mhz`, `status`, `raw`, `rrssi`, `dist_m` (raw · 150/(4.096 · 1625)), `corr_m` (+ Semtech level correction), `dt_us` |
| `Baro` | LoRa `$LRB` | `pressure_pa`, `temp_c`, `status` (`ok`, `not_ready`, `fail`) |
| `RemoteBaro` | LoRa `$LRY` | `source_id` (`lora:<n>`), `site_id`, `pressure_pa`/`temp_c` (None if the sender has no valid pressure), `rssi_dbm`, `snr_db` |
| `SyncState` | LoRa `$LRT`, `$LRA`, `$LRE` | `frame`, `root`, `hops`, `parent`, `reason` (firmware tokens `start`, `allein`, `eltern`, `neue_wurzel`, `wurzel_weg`, `sprung`; `stations`/`stations_blind` with `active_stations`; `sync_tx_ok`/`_late`/`_fail`), `net_off_us` |
| `DeviceStatus` | LoRa `$LRS`, BLE `$CSS`, markers | `state` (`synced`/`unsynced`, `seek`/`standby`, `connected`, `disconnected`, `no_data`, `restarted`), `uptime_s`, `fw`, `reboots`, `reset_hex`, `restarted`, `info` (LoRa: role, node, tx_dbm, start_mhz, n_ch, windows, synced, root, hops, parent, net_off_us; `node_mismatch` if the firmware reports a different node than `box.yaml`; BLE: `n_conn`, `n_lines`, `imu_out`, `imu_resync`, `imu_full`, `imu_nocap`, `cmd_drop`). **BLE `$CSI`** → `state="info"`, `info` = all fields of the self description; also stored in `session.yaml` under the device. The box sends `INFO` after every open; `$NAK,…` = firmware before protocol 13 |
| `AnchorSighting` | BLE `$CSA` | `anchor_id`, `rssi_dbm`, `vbatt_mv`, `site_id`, `uptime_s` (whole minutes; None once saturated), `reboots`, `reset_hex`, `boot_utc_ns`, `restarted` (see below) |
| `NeighborList` | LoRa `$LRN` | `frame`, `source_id` (`lora:<n>`), `parent` (None = root), `stations`, `vehicles` (tuples, heard in the last 15 s) |
| `StationStatus` | LoRa `$LRM` | `frame`, `source_id`, `site_id`, `requested_by`, `uid`, `uptime_s`, `reset_hex`, `fw`, `root`, `hops`, `parent`, `drift_ppm`, `sync_ok`, `sync_late`, `answered`, `rates` (`{station: %}`), `rssi_dbm`, `snr_db`, `boot_utc_ns`, `restarted` (see below) |
| `StationReply` | LoRa `$LRP` (stations only) | `node`, `n_answers`, `rssi_dbm`, `snr_db`, `fei_hz`, `aborted` |
| `CommandReply` | BLE `$ACK`/`$NAK`/`$CSP` | `kind` (`ack`, `nak`, `params`), `cmd_seq`, `text`, `params` |

### Restarts of stations and tags

LoRa stations and BLE tags report their uptime only while the vehicle hears them. The library
estimates each device's start as receive time − uptime (`boot_utc_ns`) and sets `restarted`
when this start moves later than the earliest estimate since the last restart, by more than
3 s (stations) or 90 s (tags, uptime in whole minutes), plus 100 ppm of the time elapsed. A
different `uid` under the same station number also counts. A restart while the device was out of
reach is thus flagged at the next reply, with its start time, even though the uptime has grown
beyond the last value seen. A restart within the first ~90 s after a tag's previous start is not
detected. Neither `$LRA` `lost` nor a pause in ranges counts as a restart.

## Clock mapping

Per device `t_mono = dev_t + a + s · (dev_t − ref)`, estimated from the lower envelope of
reception time − device time: the minimum per bin, a straight line through the minima of the
recent bins. The wire time of each line is subtracted before. Causal, so live and replay give
identical results; `refit=True` in replay fits one line per epoch over the whole recording.

| Device | Window | Bin | `clock_ok` threshold | Measured |
|---|---|---|---|---|
| BLE board | 60 s | 2 s | residual < 0.5 ms | residual 73 µs rms (IMU), independent of bin size 1–10 s |
| LoRa v1 | 120 s | 10 s | residual < 5 ms | residual 0.26 ms |

LoRa bins are a multiple of the 5 s superframe, because the output in a node's own sync frame
comes ≈ 15 ms earlier; 2 s bins gave a residual of 6.5 ms. `clock_ok` is possible after 5 bins
(LoRa ≈ 50 s, BLE ≈ 10 s). A new epoch starts when the device restarts (line counter or uptime
falls, device time jumps back > 1 s; also detected across an unplug) and whenever the port is
opened. `ClockStatus.drift_ppm` = rate of the device clock against the host (negative = device
clock slow).

## Recording

Every start creates `<record_dir>/<YYYY-MM-DDTHH-MM-SS>/`:

- `<stream>.log` per port (`lora0.log`, `ble0-data.log`, `ble0-log.log`): lines
  `<rx_mono_ns> <rx_real_ns> <raw line>`, invalid UTF-8 as `\xHH`. Library markers as
  `# radio_ranging_io open|close|no_data <detail>`.
- `session.yaml`: start, end, host, library version, devices with port and firmware, copies of
  all configuration files, counters at the end.
- `clock.log`: one JSON line per completed bin (device, epoch, offset, drift, residual).
- `tx.log`: commands sent.

Buffers are flushed at least every 100 ms (no fsync). The first `settle_s` (1 s) after opening
a port are recorded but not evaluated (an ST-LINK virtual COM port may still deliver old lines).

Default record directory: `~/radio_ranging_sessions` or `$RADIO_RANGING_IO_RECORD_DIR`.

## Error behaviour

Broken lines are dropped and counted (`stats()`: checksum, format, unknown type, gaps in `seq`,
restarts, dropped firmware log messages; BLE `lines_lost` from the line counter in `$CSS`),
never guessed. A `$CSI` with a median window ≠ 1 or a failing IMU is reported once per device in
the log ("median window N (raw measurements need 1)", "IMU not responding"). Device gone:
`DeviceStatus(state="disconnected")`, reopen attempt every second. Nothing received for
`no_data_s` (5 s) after opening: `DeviceStatus(state="no_data")` and the warning "unplug and
replug the board".
