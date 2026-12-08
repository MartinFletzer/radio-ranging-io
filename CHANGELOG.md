# Changelog

## 0.2.1

- `export` no longer fails on recordings with LoRa station status: the per-station
  reception rates (integer keys) become columns `rates_<station>`.
- Project homepage: https://github.com/MartinFletzer/radio-ranging-io

## 0.2.0

- LoRa `$LRN` (neighbour list) → `NeighborList` and `$LRM` (station status reply) →
  `StationStatus`; export tables `neighbors` and `station_status`.
- LoRa: firmware shell prompt in front of a line is skipped; a line of unknown type within
  version 1 keeps the line counter (no false gap, restart still detected).
- Restarts of LoRa stations and BLE tags from their start time (receive time − uptime), also
  when the device was out of reach in between: `restarted` and `boot_utc_ns` in
  `StationStatus` and `AnchorSighting`; `AnchorSighting` now carries `uptime_s`, `reboots`,
  `reset_hex`.
- `info`: longest pause per anchor, battery per tag, per station device id, firmware, uptime,
  reception rates, and restarts with start times per station and tag.

## 0.1.0

First public release.

- Parsers for the BLE channel-sounding board (`$CSR` all versions, `$IMU`, `$CSS`, `$CSA`,
  `$CSI`, `$ACK`/`$NAK`/`$CSP`) and the LoRa SX1280 ranging node (format v1 `$LR*`, legacy
  text format v0).
- Clock mapping device time → host time (lower envelope, causal), restart and reconnect
  detection, line loss from firmware counters.
- `Box` with reader threads, exclusive serial access, automatic reopen, commands with
  acknowledgement; raw recording, replay with identical output, `TimeOrderedMerger`.
- CSV and Parquet export, command line tool (`record`, `info`, `export`, `selftest`), udev and
  systemd examples, ROS 2 bridge example.
- Verified on hardware with both device types: 10–12 min runs with live == replay, no checksum
  errors or lost lines; unplugging, restarts and anchor/station dropouts handled.
