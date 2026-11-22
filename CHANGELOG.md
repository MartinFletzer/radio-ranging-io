# Changelog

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
