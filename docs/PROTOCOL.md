# Device line protocols

`radio_ranging_io` reads two kinds of devices over serial ports. Both send one record per line,
framed NMEA style: `$<TYPE>,<field>,…*<XX>` where `XX` is the XOR (two hex digits) of all
characters between `$` and `*`. Lines with a wrong checksum are dropped and counted. An empty
field means "no value" and becomes `None`, never 0. Lines without a leading `$` (boot messages,
firmware log text) are recorded but not parsed. Fields are only ever appended in newer
versions; the parser accepts shorter (older) lines.

The library API (measurement classes, clock mapping, recording format) is described in
[API.md](API.md).

## 1. BLE channel-sounding board (`type: ble_board`)

A nRF54L15-based vehicle board (initiator) that measures distances to BLE anchors with Bluetooth
channel sounding and carries an IMU. Two serial ports (dual USB-UART bridge):

- **data**: 1 000 000 Bd, all lines below
- **log**: 115 200 Bd, firmware log text; recorded, not parsed

### `$CSR` – one distance measurement

```
$CSR,<anchor_id>,<dist_pbr_m>,<dist_rtt_m>,<n_rtt>,<dist_ps_m>,<dist_best_m>,<q>,<ap>,<rssi_dbm>,<nadm>,<tone_hi_pct>,<n_ch>,<bit_err>,<dev_t_ms>,<proc>,<site_installation>,<site_anchor>*XX
```

| Field | Type | Meaning |
|---|---|---|
| anchor_id | str | BLE address of the anchor. Key for per-device calibration `(anchor_id, ap)` |
| dist_pbr_m, dist_rtt_m, dist_ps_m, dist_best_m | float/empty | distance per method: phase-based ranging, round-trip timing, phase slope, best choice of the stack |
| n_rtt | int | number of RTT samples |
| q | int | `0` = unusable according to the stack |
| ap | int | antenna path; an anchor with two antennas yields two lines per procedure |
| rssi_dbm, nadm, tone_hi_pct, n_ch, bit_err | int/empty | quality fields of the procedure (`nadm` is empty on nRF54L15) |
| dev_t_ms | int | measurement time in device uptime (ms), end of the local procedure. The line arrives later (results are transferred over GATT) |
| proc | int | procedure counter (16 bit, wraps) |
| site_installation, site_anchor | int/empty | location id stored in the anchor; key for the anchor map. Empty = not provisioned |

At least 5 fields; older firmware sends fewer.

### `$IMU` – one IMU sample (~208 Hz)

```
$IMU,<t_us>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>,<temp>*XX
```

- `t_us`: sample time in device uptime (µs, 64 bit), captured in hardware on the data-ready
  interrupt; same clock as `dev_t_ms`. A smaller value than before means the device restarted.
- Raw int16 values of an ST ASM330LHH: acceleration `raw · 0.244e-3 · 9.80665` m/s² (±8 g),
  angular rate `raw · 17.5e-3 · π/180` rad/s (±500 °/s), temperature `25 + raw/256` °C.
- Axes are the sensor axes; the mounting is described in `box.yaml` (`frames`).
- Gaps in `t_us` are real dropouts. The nominal rate comes from the IMU's internal oscillator
  (±10 %); use `t_us`, not the nominal rate.

### `$CSS` – status, every second and on state change

```
$CSS,<state>,<n_conn>,<uptime_s>,<fw>,<reboots>,<reset_hex>,<t_us>,<n_lines>,<imu_out>,<imu_resync>,<imu_full>,<imu_nocap>,<cmd_drop>*XX
```

| Field | Meaning |
|---|---|
| state | `SEEK` (ranging) or `STANDBY` |
| n_conn | connected anchors |
| uptime_s, reboots, reset_hex | uptime, reboots since power loss, reset reason bit field |
| fw | firmware version string |
| t_us | device time when the line was generated, same clock and origin as `$IMU` `t_us` |
| n_lines | number of framed lines sent since boot, including this one. The difference between two `$CSS` lines against the lines received in between gives lost lines |
| imu_out, imu_resync, imu_full, imu_nocap | IMU counters since boot (samples sent, re-synchronisations, FIFO full, samples without time capture); empty without IMU |
| cmd_drop | command bytes dropped by the receive buffer |

Older firmware sends only the first six fields (5 s period).

### `$CSA` – anchor sighting (rate limited)

```
$CSA,<anchor_id>,<rssi_dbm>,<vbatt_mv>,<uptime_s>,<reboots>,<reset_hex>,<tele_ver>,<site_installation>,<site_anchor>,<t_us>*XX
```

Advertising of an anchor as seen by the board, with the anchor's own telemetry (battery,
uptime, reboots). `t_us` is the device time of the scan report. No distance.
Telemetry version 3: `uptime_s` in whole minutes (u16 minutes, saturates after 45.5 days),
refreshed every 10 s; `reboots` counts warm resets and returns to 0 after a power loss.

### `$CSI` – self description (at boot, every 60 s, on `INFO`)

```
$CSI,<iface>,<fw>,<board>,<dev_id>,<mode>,<median>,<max_conn>,<ant_paths>,<imu>,<imu_odr_hz>,<imu_fs_g>,<imu_fs_dps>,<baud>*XX
```

Protocol version (`13`), firmware, board name, chip device id, ranging mode, median window
(1 = raw procedures), max. connections, antenna paths, IMU state (`OK`, `NONE`, `FAIL`) and
nominal IMU settings, data baud rate. The library asks for it with `INFO` after every open and
stores it in the session.

### Commands host → board

```
$CMD,<seq>,<verb>*XX        verb: SEEK | STANDBY | PING | INFO | GET | SET,<name>,<value>
```

Replies: `$ACK,<seq>,<verb>*XX`, `$NAK,<seq>,<reason>*XX`, `$CSP,<name>,<value>,…*XX`
(parameter list). `seq` increases monotonically. `STANDBY` is a lease; without refresh the
board returns to `SEEK`.

## 2. LoRa ranging node, SX1280 (`type: lora_nucleo`, `format: v1`)

A microcontroller board with an SX1280 module. One serial port, 115 200 Bd. A board is either a
fixed **station** (role `S`) or a **vehicle** (role `F`), identified by a node number
(stations 1–47, vehicles 48–51 in the reference firmware). All nodes share a network time in
1 s frames; every node sends a sync packet every 5 s (time, root, air pressure). A vehicle
measures in its own time window; one measurement to a station consists of up to 10 ranging
exchanges on different channels. Vehicles do not range to each other.

```
$LRX,1,<seq>,<t_us>,<node>,<meas>,<k>,<f_mhz>,<status>,<raw>,<rrssi>,<dt_us>,<code>*XX          one exchange (vehicle)
$LRR,1,<seq>,<t_us>,<node>,<meas>,<status>,<n_ok>,<n_ex>,<n_ch>,<dur_us>,<dist_raw>,<dist_corr>,<dist_poly>,<iqr>,<rrssi>,<code>*XX   one measurement
$LRB,1,<seq>,<t_us>,<status>,<press_pa>,<temp_c>,<code>*XX                                     own barometer, 1/s
$LRY,1,<seq>,<t_us>,<frame>,<from>,<role>,<root>,<hops>,<age>,<baro_status>,<press_pa>,<temp_c>,<rssi_dbm>,<snr_db>,<corr_us>,<read_us>,<follow>,<net_off_us>*XX   sync packet received
$LRE,1,<seq>,<t_us>,<frame>,<status>,<dur_us>,<prep_us>,<code>*XX                              own sync packet sent
$LRT,1,<seq>,<t_us>,<frame>,<reason>,<root>,<hops>,<parent>,<net_off_us>*XX                    time master change
$LRA,1,<seq>,<t_us>,<frame>,<active>,<new>,<lost>,<blind>*XX                                   station list (vehicle)
$LRP,1,<seq>,<t_us>,<node>,<n>,<rssi_dbm>,<snr_db>,<fei_hz>,<aborted>*XX                       measurement answered (station)
$LRN,1,<seq>,<t_us>,<frame>,<from>,<parent>,<stations>,<vehicles>*XX                           neighbour list of a sync packet
$LRM,1,<seq>,<t_us>,<frame>,<from>,<req_by>,<uid>,<uptime_s>,<reset_hex>,<fw>,<root>,<hops>,<parent>,<drift_ppm>,<sync_ok>,<sync_late>,<answered>,<rates>,<rssi_dbm>,<snr_db>*XX   station status reply
$LRS,1,<seq>,<t_us>,<uptime_s>,<fw>,<role>,<node>,<tx_dbm>,<start_mhz>,<n_ch>,<windows>,<reboots>,<reset_hex>,<synced>,<root>,<hops>,<parent>,<net_off_us>*XX   status, at boot and every 5 s
```

- The second field is the format version (`1`). `seq` counts all `$` lines from 0 at boot
  (smaller = restart, gap = lines lost).
- `t_us` is device time in µs since boot (64 bit, monotonic). `$LRX`: interrupt of the
  exchange (empty without interrupt); `$LRR`: start of the measurement, its middle is
  `t_us + dur_us/2`; `$LRY`: packet reception. Network time = `t_us + net_off_us`.
- `$LRX` raw result: distance `raw · 150 / (4.096 · 1625)` m; `rrssi` selects the Semtech level
  correction. `meas` links exchanges to their measurement.
- `$LRR` status: `OK`, `INVALID` (fewer than 6 valid exchanges, IQR above 20 m or out of range;
  values are still present), otherwise the status of the first exchange (`TIMEOUT`, `NO_IRQ`,
  `UNKNOWN_IRQ`, `FAIL` with `code`). Distances in m: median of raw values, after level
  correction, after the Semtech short-range polynomial. No calibration offset applied; the
  library applies `calibration.yaml` to `dist_poly`.
- `$LRY` `baro_status` 0 = pressure valid, otherwise pressure and temperature are empty. Use:
  pressure of the stations as height reference.
- `$LRT` reasons: `start`, `allein`, `eltern`, `neue_wurzel`, `wurzel_weg`, `sprung`
  (firmware tokens: start, alone, parent, new root, root lost, jump).
- `$LRA` `lost` means the vehicle no longer hears a station; out of reach is not a failure.
- `$LRN` follows every received sync packet (and every own one): the sender's parent (empty =
  root) and the stations (1–16) and vehicles (48–51) it heard in the last 15 s, as `1/4/7`.
- `$LRM`: a vehicle asks one station it hears per own sync packet, in turn; the station answers
  on the meta slot of the next frame. Only stations within reach of the vehicle answer; replies
  are not relayed. `uid` = device id (8 hex; two ids under one number = number used twice),
  `uptime_s` (32 bit), `reset_hex`, `fw` (7 hex, `+` = dirty), the station's clock tree
  (`root`, `hops`, `parent`, `drift_ppm`), 16-bit counters `sync_ok`, `sync_late`, `answered`
  (wrap around), `rates` = reception rate per neighbour station in % as `1:98/3:40`, and RSSI/SNR
  of the reply (empty in the station's own output).
- New line types may appear within version 1. A line of unknown type is counted
  (`unknown_type`) and skipped; its line counter still counts, so it is no gap.
- The firmware shell prompt (`lora> `) may precede a line; the line is read from the first
  `$LR`.
- Output is buffered in the firmware (every 20 ms). On opening the port the ST-LINK virtual COM
  port may still deliver old lines; the library records but does not evaluate the first
  `settle_s`.

### Legacy text format (`format: v0`)

Older firmware printed unframed text lines (`[RNG]`, `[RNGX]`, `[SYN]`, `[TAKT]`, `[STA]`,
`[BARO]`) with a millisecond uptime. The library still parses them for old recordings; see
`parsers/lora.py`.
