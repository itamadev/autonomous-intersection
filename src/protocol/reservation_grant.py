from __future__ import annotations
from dataclasses import dataclass, field
from typing import List
from src.state.tile_time_pair import TileTimePair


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
    preempted_vehicle_ids: List[str] = field(default_factory=list)
    """
    Vehicles whose reservations must be released for this grant to hold.

    The policy decides who is displaced; the manager performs the release. A
    policy that mutated the table directly would break the contract that makes
    policies interchangeable and would leave the manager's grant bookkeeping
    inconsistent with the table it is supposed to describe.
    """
