from .base import Drone, DryRunDrone
from .sim import Box, Room, SimDrone


def make_drone(kind: str, **kw) -> Drone:
    kind = kind.lower()
    if kind == "sim":
        return SimDrone(**kw)
    if kind == "mavlink":
        from .mavlink import MavlinkDrone

        return MavlinkDrone(**kw)
    raise ValueError(f"unknown drone backend: {kind}")


__all__ = ["Box", "Drone", "DryRunDrone", "Room", "SimDrone", "make_drone"]
