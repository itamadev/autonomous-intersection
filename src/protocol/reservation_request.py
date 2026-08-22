from __future__ import annotations
import uuid
import time
from dataclasses import dataclass, field
from typing import List
from src.protocol.vehicle_priority import VehiclePriority
from src.state.tile_time_pair import TileTimePair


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
    approach_id: str = ""       # road the vehicle is approaching on
    approach_bearing: float = 0.0   # direction of travel, degrees, 0 = North
    priority: VehiclePriority = VehiclePriority.NORMAL
    """
    Which arm of the intersection the vehicle is arriving from, as an
    identifier and as a compass bearing.

    AIM needs neither — the trajectory already says exactly which space is
    wanted. A signalised controller needs the bearing: a traffic light greens
    one direction of travel at a time, and only the arms' geometry says which
    movements may run together. Grouping by anything other than direction lets
    crossing arms share a phase.
    """

    def __post_init__(self) -> None:
        if self.speed < 0:
            raise ValueError("Speed cannot be negative.")
        if self.length <= 0 or self.width <= 0:
            raise ValueError(
                f"Vehicle dimensions must be positive, "
                f"got length={self.length}, width={self.width}."
            )
        if not self.trajectory:
            raise ValueError("Trajectory must contain at least one TileTimePair.")
