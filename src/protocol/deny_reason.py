"""Reasons an IntersectionManager can refuse a reservation."""
from __future__ import annotations

from enum import Enum, auto


class DenyReason(Enum):
    CONFLICT         = auto()   # tile-time conflict with existing reservation
    MANAGER_FULL     = auto()   # reservation table at capacity
    INVALID_REQUEST  = auto()   # malformed trajectory or missing fields
    TIMEOUT          = auto()   # manager did not process in time
