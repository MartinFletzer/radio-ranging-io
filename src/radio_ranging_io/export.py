"""Export a recording: one table per measurement type, CSV or Parquet (see docs/PROTOCOL.md)."""
from __future__ import annotations

import csv
import dataclasses
import enum
import json
import os

from .box import replay_all
from .types import (AnchorSighting, Baro, CommandReply, DeviceStatus, ImuSample, Range,
                    RangeExchange, RemoteBaro, StationReply, SyncState, NeighborList,
                    StationStatus)

TABLES = {ImuSample: "imu", Range: "range", RangeExchange: "exchange", Baro: "baro",
          RemoteBaro: "remote_baro", SyncState: "sync", DeviceStatus: "status",
          AnchorSighting: "sighting", StationReply: "station_reply", CommandReply: "command",
          NeighborList: "neighbors", StationStatus: "station_status"}
PREFIX = {"dists": "dist_", "quality": "q_", "info": "info_", "params": "p_"}


def flatten(m) -> dict:
    row = {}
    for f in dataclasses.fields(m):
        v = getattr(m, f.name)
        if isinstance(v, dict):
            for k, x in v.items():
                row[PREFIX.get(f.name, f.name + "_") + str(k)] = x   # rates: {station: %}
        elif isinstance(v, tuple) and f.name in ("acc", "gyro"):
            for ax, x in zip("xyz", v):
                row[f"{f.name}_{ax}"] = x
        elif isinstance(v, tuple):
            row[f.name] = "/".join(map(str, v))
        elif isinstance(v, enum.Enum):
            row[f.name] = v.value
        else:
            row[f.name] = v
    return row


def tables(measurements) -> dict:
    out: dict = {}
    for m in measurements:
        out.setdefault(TABLES[type(m)], []).append(flatten(m))
    return out


def _columns(rows: list) -> list:
    cols: dict = {}
    for r in rows:
        for k in r:
            cols.setdefault(k, None)
    return list(cols)


def export(session: str, out_dir: str | None = None, fmt: str = "csv",
           refit: bool = False) -> dict:
    out_dir = out_dir or os.path.join(session, "export")
    os.makedirs(out_dir, exist_ok=True)
    t = tables(replay_all(session, refit=refit))
    clock_path = os.path.join(session, "clock.log")
    if os.path.exists(clock_path):
        with open(clock_path, encoding="utf-8") as f:
            t["clock"] = [json.loads(x) for x in f if x.strip()]
    written = {}
    for name, rows in t.items():
        cols = _columns(rows)
        if fmt == "parquet":
            import pyarrow as pa
            import pyarrow.parquet as pq
            path = os.path.join(out_dir, f"{name}.parquet")
            # all columns of all rows (from_pylist would only take those of the first row)
            pq.write_table(pa.Table.from_pydict({c: [r.get(c) for r in rows] for c in cols}),
                           path)
        else:
            path = os.path.join(out_dir, f"{name}.csv")
            with open(path, "w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=cols)
                w.writeheader()
                for r in rows:
                    w.writerow({k: "" if v is None else v for k, v in r.items()})
        written[name] = (path, len(rows))
    return written
