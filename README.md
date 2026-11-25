# radio_ranging_io

Python library for vehicle-mounted radio ranging sensors. It reads

- a **BLE channel-sounding board** (nRF54L15 initiator with IMU): distances to BLE anchors,
  anchor sightings, IMU samples, status, and
- a **LoRa ranging node** (SX1280 on a microcontroller board): distances to fixed stations,
  every single ranging exchange, barometer, network time and status,

checks every line (checksum, line counter), maps the device clocks to host time and delivers
typed measurements with time stamps. Everything is recorded raw; a recording can be replayed
with the same API and yields exactly the same measurements as live. **No ROS dependency**; an
example shows how to bridge to ROS 2.

- Device line formats: [docs/PROTOCOL.md](docs/PROTOCOL.md)
- Measurement classes, clock mapping, recording format: [docs/API.md](docs/API.md)

## Installation

Dependencies: `pyserial`, `pyyaml`; optional `pyarrow` (Parquet export). Python ≥ 3.10, Linux.

```bash
pip install .                 # or: pip install radio_ranging_io-<version>.whl
pip install .[export,test]    # with Parquet export and pytest
```

On systems that forbid a system-wide `pip` (e.g. Debian 12/13) run from the source tree with
the distribution packages `python3-serial` and `python3-yaml`:

```bash
PYTHONPATH=src python3 -m radio_ranging_io.cli record examples/box-lora.yaml
```

## Usage

```python
from radio_ranging_io import Box, Range, ImuSample

box = Box.from_config("box.yaml")             # validates the configuration, opens nothing yet
box.start(record_dir="/data/sessions")        # open ports, recording starts
for m in box.measurements(timeout=1.0):       # blocking, ends after box.stop()
    if isinstance(m, Range) and m.range_m is not None:
        print(m.anchor_id, m.status.value, m.range_m, m.t_utc_ns, m.clock_ok)
box.stop()

# or callbacks (run in a dispatcher thread, do not block):
box.on(ImuSample, lambda m: ...)

# replay, same API (speed=0: as fast as possible; refit=True: clock mapping over the whole
# recording instead of causal)
rep = Box.replay("/data/sessions/2026-01-01T12-00-00", speed=0)
for m in rep.measurements():
    ...
```

Further queries: `box.clock_status()`, `box.stats()` (lines, dropped, gaps, restarts, lost
lines), `box.anchors()`, `box.lever_arms()`, `box.imu_noise()`, `box.send("ble0", "STANDBY")`
(command to the BLE board; returns a future resolved by `$ACK`/`$NAK`).

Measurement classes: `ImuSample`, `Range` (BLE and LoRa), `RangeExchange` (LoRa, every exchange
raw), `Baro`, `RemoteBaro` (air pressure of other LoRa nodes), `SyncState` (LoRa network time,
station list), `DeviceStatus`, `AnchorSighting` (BLE tag battery, uptime, restarts),
`StationReply`, `CommandReply`, `NeighborList` (who hears whom in the LoRa network),
`StationStatus` (status reply of a LoRa station: device id, uptime, restarts, reception rates).

## Command line

```bash
radio-ranging-io record box.yaml [--dir ~/radio_ranging_sessions] [--duration 600]   # record only
radio-ranging-io info <session> [--refit]     # duration, rates, status, gaps, restarts, clock
radio-ranging-io export <session> [--format csv|parquet] [--refit]
radio-ranging-io selftest                     # parsers and clock mapping without hardware
```

## Configuration

Examples in `examples/`: `box.yaml` (devices, lever arms, clock mapping), `anchors.yaml`
(stations and anchors in a local ENU frame), `calibration.yaml` (offsets per anchor and antenna
path, or per vehicle and station), `imu.yaml`. The files are copied into the session's
`session.yaml` at start; replay uses that copy.

## Operation

- **Stable device names:** copy `udev/99-radio-ranging-io.rules` to `/etc/udev/rules.d/`, enter
  your serial numbers, reload and replug. The rule also keeps ModemManager away from ST-LINK
  virtual COM ports (otherwise the port can stop delivering data; the library then reports
  `DeviceStatus(state="no_data")`, and replugging the board helps).
- **Recording as a service:** `systemd/radio-ranging-io-record.service`.
- **Containers:** pass the ports with `--device`, run as a user in `dialout`/`plugdev`, mount a
  volume for the recordings. Only one process can open the ports (they are opened exclusively).
- **ROS 2:** `examples/ros2_bridge.py` shows a possible mapping (example only).

## Tests

```bash
python3 -m venv .venv && .venv/bin/pip install -e .[test,export]
.venv/bin/python -m pytest -q
```

Without hardware: parsers with lines recorded from real devices, error cases, clock mapping in a
simulator, end to end over pseudo terminals (live == replay), unplugging and replugging a device
including a restart while unplugged.

## License

BSD 3-Clause, see [LICENSE](LICENSE). `src/radio_ranging_io/semtech.py` contains the SX1280
ranging correction table and polynomial from Semtech's SX1280 driver (Revised BSD License,
[LICENSES/Semtech-BSD.txt](LICENSES/Semtech-BSD.txt)).
