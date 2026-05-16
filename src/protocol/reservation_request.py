from __future__ import annotations
import uuid
import time
from dataclasses import dataclass, field
from typing import List
from ..state.tile_grid import TileTimePair


@dataclass
class ReservationRequest:
    """
    Sent by a VehicleAgent to an IntersectionManager.
    Describes the vehicle's identity, physical dimensions, and the
    exact set of (tile, timestep) pairs it expects to occupy.
    """
    vehicle_id: str
    length: float           # metres
    width: float            # metres
    arrival_time: float     # simulation timestamp (seconds)
    speed: float            # m/s at arrival
    trajectory: List[TileTimePair]
    request_id: str = field(default_factory=lambda: str(uuid.uuid4()))
    timestamp: float = field(default_factory=time.time)

    def __post_init__(self) -> None:
        if self.speed < 0:
            raise ValueError("Speed cannot be negative.")
        if not self.trajectory:
            raise ValueError("Trajectory must contain at least one TileTimePair.")
