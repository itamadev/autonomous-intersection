from __future__ import annotations
from dataclasses import dataclass
from src.protocol.deny_reason import DenyReason




@dataclass
class ReservationDeny:
    """
    Sent by IntersectionManager when a request cannot be granted.
    earliest_retry_time tells the vehicle when to re-request (and
    how much to decelerate in the meantime).
    """
    vehicle_id: str
    request_id: str
    reason: DenyReason
    earliest_retry_time: float          # simulation timestamp
    intersection_id: str = ""
