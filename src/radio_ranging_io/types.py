"""Measurement types and helper types (see docs/PROTOCOL.md).

All measurements are immutable. Times in ns (host) or us (device). Empty fields are None,
never 0. SI units.
"""
from __future__ import annotations

import enum
from dataclasses import dataclass, field


class Tech(enum.Enum):
    BLE_CS = "ble_cs"
    LORA = "lora"


class RangeStatus(enum.Enum):
    OK = "ok"
    INVALID = "invalid"
    TIMEOUT = "timeout"
    FAIL = "fail"
    NO_IRQ = "no_irq"
    UNKNOWN_IRQ = "unknown_irq"


@dataclass(frozen=True, slots=True)
class Measurement:
    """Common fields.

    t_utc_ns, t_mono_ns: measurement time (mapped device time). dev_t_us: device time of the
    measurement. Exception: a RangeExchange with status NO_IRQ/FAIL has no device timestamp
    (the firmware does not provide one); then dev_t_us, t_mono_ns and t_utc_ns are None.
    """
    t_utc_ns: int | None
    t_mono_ns: int | None
    device: str
    dev_t_us: int | None
    seq: int | None
    clock_ok: bool
    rx_mono_ns: int


@dataclass(frozen=True, slots=True)
class ImuSample(Measurement):
    acc: tuple[float, float, float]
    gyro: tuple[float, float, float]
    temp_c: float
    raw: tuple[int, ...]


@dataclass(frozen=True, slots=True)
class Range(Measurement):
    tech: Tech
    anchor_id: str
    site_id: str | None
    ap: int | None
    status: RangeStatus
    range_m: float | None
    range_raw_m: float | None
    sigma_m: float | None
    dists: dict = field(default_factory=dict)
    quality: dict = field(default_factory=dict)


@dataclass(frozen=True, slots=True)
class RangeExchange(Measurement):
    anchor_id: str
    site_id: str | None
    meas: int
    k: int
    f_mhz: int | None
    status: RangeStatus
    raw: int | None
    rrssi: int | None
    dist_m: float | None
    corr_m: float | None
    dt_us: int | None


@dataclass(frozen=True, slots=True)
class Baro(Measurement):
    pressure_pa: float | None
    temp_c: float | None
    status: str


@dataclass(frozen=True, slots=True)
class RemoteBaro(Measurement):
    source_id: str
    site_id: str | None
    pressure_pa: float | None
    temp_c: float | None
    rssi_dbm: float | None
    snr_db: float | None


@dataclass(frozen=True, slots=True)
class SyncState(Measurement):
    frame: int | None
    root: int | None
    hops: int | None
    parent: int | None
    reason: str | None
    active_stations: tuple[int, ...] | None
    net_off_us: int | None


@dataclass(frozen=True, slots=True)
class DeviceStatus(Measurement):
    state: str
    uptime_s: float | None
    fw: str | None
    reboots: int | None
    reset_hex: str | None
    restarted: bool
    info: dict = field(default_factory=dict)


@dataclass(frozen=True, slots=True)
class AnchorSighting(Measurement):
    """$CSA: advertising of a BLE anchor (tag) with its own telemetry."""
    anchor_id: str
    rssi_dbm: int | None
    vbatt_mv: int | None
    site_id: str | None
    uptime_s: int | None = None     # whole minutes (tag telemetry v3); None once saturated
    reboots: int | None = None      # warm resets since the last power loss (0 after power loss)
    reset_hex: str | None = None
    boot_utc_ns: int | None = None  # estimated start of the tag (receive time - uptime)
    restarted: bool = False         # start time moved since the last sighting of this tag


@dataclass(frozen=True, slots=True)
class StationReply(Measurement):
    """$LRP: a station answered a measurement (only output on stations, e.g. station 1)."""
    node: int
    n_answers: int | None
    rssi_dbm: float | None
    snr_db: float | None
    fei_hz: int | None
    aborted: bool


@dataclass(frozen=True, slots=True)
class NeighborList(Measurement):
    """$LRN: whom a LoRa node hears, as reported in its sync packet (or the own list)."""
    frame: int | None
    source_id: str                  # sender "lora:<n>"
    parent: int | None              # node the sender takes its clock from; None = root
    stations: tuple[int, ...]       # stations heard in the last 15 s
    vehicles: tuple[int, ...]       # vehicles heard in the last 15 s


@dataclass(frozen=True, slots=True)
class StationStatus(Measurement):
    """$LRM: status reply of a LoRa station on the meta channel."""
    frame: int | None
    source_id: str                  # replying station "lora:<n>"
    site_id: str | None
    requested_by: int | None        # vehicle that asked
    uid: str | None                 # device id (different uid under one number = duplicate)
    uptime_s: int | None
    reset_hex: str | None
    fw: str | None
    root: int | None
    hops: int | None
    parent: int | None
    drift_ppm: float | None         # rate against its parent
    sync_ok: int | None             # 16-bit counters, wrap around
    sync_late: int | None
    answered: int | None
    rates: dict = field(default_factory=dict)   # {neighbour station: reception rate %}
    rssi_dbm: float | None = None   # None in the station's own output
    snr_db: float | None = None
    boot_utc_ns: int | None = None  # estimated start of the station (receive time - uptime)
    restarted: bool = False         # start time or uid changed since the last reply


@dataclass(frozen=True, slots=True)
class CommandReply(Measurement):
    """$ACK/$NAK/$CSP from the BLE board (reply to box.send)."""
    kind: str               # "ack" | "nak" | "params"
    cmd_seq: int | None
    text: str | None        # verb or reason
    params: dict = field(default_factory=dict)


MEASUREMENT_TYPES = (ImuSample, Range, RangeExchange, Baro, RemoteBaro, SyncState,
                     DeviceStatus, AnchorSighting, StationReply, CommandReply, NeighborList,
                     StationStatus)


@dataclass(frozen=True, slots=True)
class ClockStatus:
    epoch: int
    offset_ns: float | None     # rx - dev_t (ns) at the epoch reference point
    drift_ppm: float            # device clock rate vs. host, negative = device clock runs slow
    residual_us: float | None
    n_points: int
    ok: bool


@dataclass
class DeviceStats:
    lines: int = 0
    text_lines: int = 0
    bad_checksum: int = 0
    bad_format: int = 0
    unknown_type: int = 0
    seq_gaps: int = 0
    seq_lost: int = 0
    restarts: int = 0
    skipped_startup: int = 0
    reconnects: int = 0
    log_dropped: int = 0
    lines_lost: int = 0        # BLE v13: $CSS n_lines vs. lines received
    measurements: int = 0
    by_type: dict = field(default_factory=dict)


@dataclass(frozen=True, slots=True)
class Pose:
    parent: str | None
    xyz: tuple[float, float, float]
    rpy: tuple[float, float, float]


@dataclass(frozen=True, slots=True)
class Anchor:
    site_id: str
    tech: Tech
    xyz: tuple[float, float, float]


@dataclass(frozen=True, slots=True)
class ImuNoise:
    accelerometer_noise_density: float | None
    accelerometer_random_walk: float | None
    gyroscope_noise_density: float | None
    gyroscope_random_walk: float | None
    update_rate: float | None
