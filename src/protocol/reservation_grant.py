from __future__ import annotations
from dataclasses import dataclass, field
from typing import List
from ..state.tile_grid import TileTimePair


@dataclass
class ReservationGrant:
    """
    Sent by IntersectionManager to VehicleAgent upon successful reservation.
    The vehicle must follow the confirmed speed profile precisely.
    """
    vehicle_id: str
    request_id: str
    confirmed_arrival_time: float       # simulation timestamp
    speed_profile: List[float]          # m/s per simulation tick until cleared
    reserved_tiles: List[TileTimePair]
    intersection_id: str = ""
