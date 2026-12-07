"""radio_ranging_io - read the sensors of a sensor box (BLE channel-sounding board,
NUCLEO + SX1280 LoRa shield) over serial, validate the lines, map device clocks to host time
and record/replay them. No ROS dependency.

Specification: docs/PROTOCOL.md.
"""
__version__ = "0.2.0"

from .config import BoxConfig, ConfigError, load_config  # noqa: E402
from .types import (Anchor, AnchorSighting, Baro, ClockStatus, CommandReply,  # noqa: E402
                    DeviceStats, DeviceStatus, ImuNoise, ImuSample, Measurement, Pose, Range,
                    RangeExchange, RangeStatus, RemoteBaro, StationReply, SyncState, Tech,
                    NeighborList, StationStatus)
from .box import Box, ReplayBox, replay_all  # noqa: E402
from .merger import TimeOrderedMerger  # noqa: E402

__all__ = [
    "Box", "ReplayBox", "replay_all", "TimeOrderedMerger", "load_config", "BoxConfig",
    "ConfigError", "Measurement", "ImuSample", "Range", "RangeExchange", "Baro", "RemoteBaro",
    "SyncState", "DeviceStatus", "AnchorSighting", "StationReply", "CommandReply", "Tech",
    "RangeStatus", "ClockStatus", "DeviceStats", "Anchor", "Pose", "ImuNoise", "NeighborList",
    "StationStatus",
]
