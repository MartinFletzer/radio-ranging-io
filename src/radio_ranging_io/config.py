"""Configuration: box.yaml, anchors.yaml, calibration.yaml, imu.yaml (see docs/PROTOCOL.md)."""
from __future__ import annotations

import os
from dataclasses import dataclass, field

import yaml

from .types import Anchor, ImuNoise, Pose, Tech


class ConfigError(ValueError):
    pass


DEVICE_TYPES = ("ble_board", "lora_nucleo")
LORA_FORMATS = ("v0", "v1")


@dataclass(frozen=True)
class PortConfig:
    """One serial port. `stream` = name of the recording file without .log."""
    device: str
    stream: str
    path: str
    baud: int
    parse: bool


@dataclass(frozen=True)
class DeviceConfig:
    name: str
    type: str
    port: str
    baud: int
    log_port: str | None = None
    log_baud: int = 115200
    format: str = "v1"
    node: int | None = None

    def ports(self) -> list[PortConfig]:
        if self.type == "ble_board":
            out = [PortConfig(self.name, f"{self.name}-data", self.port, self.baud, True)]
            if self.log_port:
                out.append(PortConfig(self.name, f"{self.name}-log", self.log_port,
                                      self.log_baud, False))
            return out
        return [PortConfig(self.name, self.name, self.port, self.baud, True)]


# Defaults per device kind (window_s, bin_s). LoRa: bins are a multiple of the superframe
# (5 s), because the output delay in the device's own sync frame is ~15 ms smaller (measured
# on hardware); 2 s bins sample this pattern unevenly (residual 6.5 ms instead of 0.3 ms).
CLOCK_DEFAULTS = {"ble_board": (60.0, 2.0), "lora_v1": (120.0, 10.0), "lora_v0": (120.0, 10.0)}


@dataclass(frozen=True)
class ClockConfig:
    window_s: float | None = None      # None = default for the device kind (CLOCK_DEFAULTS)
    bin_s: float | None = None
    min_bins: int = 5
    threshold_us: dict = field(default_factory=lambda: {"ble_board": 500.0, "lora_v1": 5000.0,
                                                         "lora_v0": 20000.0})
    per_kind: dict = field(default_factory=dict)   # device kind -> {window_s, bin_s}

    def params(self, kind: str) -> tuple[float, float]:
        w, b = CLOCK_DEFAULTS[kind]
        pk = self.per_kind.get(kind) or self.per_kind.get(kind.split("_")[0]) or {}
        w = float(pk.get("window_s", self.window_s if self.window_s is not None else w))
        b = float(pk.get("bin_s", self.bin_s if self.bin_s is not None else b))
        return w, b


@dataclass(frozen=True)
class Calibration:
    """Offsets in m, subtracted from the raw distance. Keys: BLE (anchor_id, ap), LoRa
    (initiator, node)."""
    ble: dict = field(default_factory=dict)
    lora: dict = field(default_factory=dict)

    def lora_offset(self, initiator: int | None, node: int) -> tuple[float | None, float | None]:
        e = self.lora.get((initiator, node)) or self.lora.get((None, node))
        return (e["offset_m"], e.get("sigma_m")) if e else (None, None)

    def ble_offset(self, anchor_id: str, ap: int | None) -> tuple[float | None, float | None]:
        e = self.ble.get((anchor_id.upper(), ap)) or self.ble.get((anchor_id.upper(), None))
        return (e["offset_m"], e.get("sigma_m")) if e else (None, None)


@dataclass(frozen=True)
class BoxConfig:
    box_id: str
    devices: dict
    frames: dict
    clock: ClockConfig
    anchors: tuple
    calibration: Calibration
    imu_noise: ImuNoise
    settle_s: float = 1.0
    no_data_s: float = 5.0
    source_files: dict = field(default_factory=dict)   # name -> text (for session.yaml)

    def anchor_site_ids(self) -> set:
        return {a.site_id for a in self.anchors}


def _load_yaml(path: str) -> tuple[dict, str]:
    try:
        with open(path, encoding="utf-8") as f:
            text = f.read()
    except OSError as e:
        raise ConfigError(f"{path}: cannot be read ({e.strerror})") from None
    try:
        data = yaml.safe_load(text)
    except yaml.YAMLError as e:
        raise ConfigError(f"{path}: not valid YAML ({e})") from None
    if data is None:
        data = {}
    if not isinstance(data, dict):
        raise ConfigError(f"{path}: top level must be a mapping")
    return data, text


def _vec3(v, where: str) -> tuple[float, float, float]:
    if not (isinstance(v, (list, tuple)) and len(v) == 3):
        raise ConfigError(f"{where}: expected three numbers, not {v!r}")
    try:
        return tuple(float(x) for x in v)  # type: ignore[return-value]
    except (TypeError, ValueError):
        raise ConfigError(f"{where}: expected three numbers, not {v!r}") from None


def _device(name: str, d, path: str) -> DeviceConfig:
    where = f"{path}: devices.{name}"
    if not isinstance(d, dict):
        raise ConfigError(f"{where}: expected a mapping")
    dev_type = d.get("type")
    if dev_type not in DEVICE_TYPES:
        raise ConfigError(f"{where}.type: {dev_type!r} unknown, allowed {DEVICE_TYPES}")
    if not d.get("port"):
        raise ConfigError(f"{where}.port missing")
    baud = d.get("baud", 1_000_000 if dev_type == "ble_board" else 115200)
    if not isinstance(baud, int) or baud <= 0:
        raise ConfigError(f"{where}.baud: expected a positive integer")
    fmt = d.get("format", "v1")
    if dev_type == "lora_nucleo" and fmt not in LORA_FORMATS:
        raise ConfigError(f"{where}.format: {fmt!r} unknown, allowed {LORA_FORMATS}")
    node = d.get("node")
    if node is not None and (not isinstance(node, int) or not 1 <= node <= 63):
        raise ConfigError(f"{where}.node: expected a number 1..63")
    unknown = set(d) - {"type", "port", "baud", "log_port", "log_baud", "format", "node"}
    if unknown:
        raise ConfigError(f"{where}: unknown keys {sorted(unknown)}")
    return DeviceConfig(name=name, type=dev_type, port=str(d["port"]), baud=baud,
                        log_port=d.get("log_port"), log_baud=d.get("log_baud", 115200),
                        format=fmt, node=node)


def _anchors(path: str | None) -> tuple:
    if not path or not os.path.exists(path):
        return ()
    data, _ = _load_yaml(path)
    out = []
    for i, a in enumerate(data.get("anchors") or []):
        where = f"{path}: anchors[{i}]"
        if not isinstance(a, dict) or "site_id" not in a:
            raise ConfigError(f"{where}: site_id missing")
        try:
            tech = Tech(a.get("tech"))
        except ValueError:
            raise ConfigError(f"{where}.tech: expected 'ble_cs' or 'lora'") from None
        out.append(Anchor(site_id=str(a["site_id"]), tech=tech, xyz=_vec3(a.get("xyz"), where)))
    return tuple(out)


def _calibration(path: str | None) -> Calibration:
    if not path or not os.path.exists(path):
        return Calibration()
    data, _ = _load_yaml(path)
    ble, lora = {}, {}
    for i, e in enumerate(data.get("lora") or []):
        where = f"{path}: lora[{i}]"
        if not isinstance(e, dict) or "node" not in e or "offset_m" not in e:
            raise ConfigError(f"{where}: expected node and offset_m")
        lora[(e.get("initiator"), int(e["node"]))] = {"offset_m": float(e["offset_m"]),
                                                      "sigma_m": e.get("sigma_m")}
    for i, e in enumerate(data.get("ble") or []):
        where = f"{path}: ble[{i}]"
        if not isinstance(e, dict) or "anchor_id" not in e or "offset_m" not in e:
            raise ConfigError(f"{where}: expected anchor_id and offset_m")
        ble[(str(e["anchor_id"]).upper(), e.get("ap"))] = {"offset_m": float(e["offset_m"]),
                                                          "sigma_m": e.get("sigma_m")}
    return Calibration(ble=ble, lora=lora)


def _imu(path: str | None) -> ImuNoise:
    data = {}
    if path and os.path.exists(path):
        data, _ = _load_yaml(path)
    g = data.get
    return ImuNoise(g("accelerometer_noise_density"), g("accelerometer_random_walk"),
                    g("gyroscope_noise_density"), g("gyroscope_random_walk"), g("update_rate"))


def load_config(path: str) -> BoxConfig:
    """Load and validate box.yaml; referenced files are resolved relative to box.yaml."""
    data, text = _load_yaml(path)
    base = os.path.dirname(os.path.abspath(path))
    if not data.get("box_id"):
        raise ConfigError(f"{path}: box_id missing")
    devs = data.get("devices")
    if not isinstance(devs, dict) or not devs:
        raise ConfigError(f"{path}: devices missing or empty")
    devices = {n: _device(n, d, path) for n, d in devs.items()}
    paths = [p.path for d in devices.values() for p in d.ports()]
    dup = {p for p in paths if paths.count(p) > 1}
    if dup:
        raise ConfigError(f"{path}: port used more than once: {sorted(dup)}")

    frames = {}
    for n, f in (data.get("frames") or {}).items():
        if not isinstance(f, dict):
            raise ConfigError(f"{path}: frames.{n}: expected a mapping")
        parent = f.get("parent")
        xyz = _vec3(f.get("xyz", [0, 0, 0]), f"{path}: frames.{n}.xyz")
        rpy = _vec3(f.get("rpy", [0, 0, 0]), f"{path}: frames.{n}.rpy")
        frames[n] = Pose(parent, xyz, rpy)
    for n, p in frames.items():
        if p.parent is not None and p.parent not in frames:
            raise ConfigError(f"{path}: frames.{n}.parent {p.parent!r} unknown")

    c = data.get("clock") or {}
    th = dict(ClockConfig().threshold_us)
    th.update(c.get("threshold_us") or {})
    per_kind = {k: c[k] for k in ("ble_board", "lora", "lora_v1", "lora_v0") if k in c}
    clock = ClockConfig(window_s=c.get("window_s"), bin_s=c.get("bin_s"),
                        min_bins=int(c.get("min_bins", 5)), threshold_us=th, per_kind=per_kind)
    for kind in CLOCK_DEFAULTS:
        w, b = clock.params(kind)
        if b <= 0 or w < b * clock.min_bins:
            raise ConfigError(f"{path}: clock ({kind}): window_s must be >= bin_s * min_bins")

    files = data.get("files") or {}
    def rel(key):
        p = files.get(key)
        return None if not p else (p if os.path.isabs(p) else os.path.join(base, p))
    sources = {"box.yaml": text}
    for key in ("anchors", "calibration", "imu"):
        p = rel(key)
        if p and not os.path.exists(p):
            raise ConfigError(f"{path}: files.{key} {p} does not exist")
        if p:
            with open(p, encoding="utf-8") as f:
                sources[os.path.basename(p)] = f.read()
    return BoxConfig(box_id=str(data["box_id"]), devices=devices, frames=frames, clock=clock,
                     anchors=_anchors(rel("anchors")), calibration=_calibration(rel("calibration")),
                     imu_noise=_imu(rel("imu")), settle_s=float(data.get("settle_s", 1.0)),
                     no_data_s=float(data.get("no_data_s", 5.0)), source_files=sources)


def config_from_text(sources: dict) -> BoxConfig:
    """Configuration from the texts stored in session.yaml (for replay)."""
    import tempfile
    box = yaml.safe_load(sources["box.yaml"]) or {}
    files = box.get("files") or {}
    box["files"] = {k: os.path.basename(v) for k, v in files.items() if v}
    sources = dict(sources, **{"box.yaml": yaml.safe_dump(box, allow_unicode=True)})
    with tempfile.TemporaryDirectory() as d:
        for name, text in sources.items():
            with open(os.path.join(d, name), "w", encoding="utf-8") as f:
                f.write(text)
        return load_config(os.path.join(d, "box.yaml"))
