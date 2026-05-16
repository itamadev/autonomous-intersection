from __future__ import annotations
from dataclasses import dataclass
from enum import Enum, auto


class DenyReason(Enum):
    CONFLICT         = auto()   # tile-time conflict with existing reservation
    MANAGER_FULL     = auto()   # reservation table at capacity
    INVALID_REQUEST  = auto()   # malformed trajectory or missing fields
    TIMEOUT          = auto()   # manager did not process in time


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
