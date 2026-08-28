"""Reasons an IntersectionManager can refuse a reservation."""
from __future__ import annotations

from enum import Enum, auto


class DenyReason(Enum):
    """
    Only the refusals that can actually be issued.

    MANAGER_FULL and TIMEOUT were declared here and produced by nothing.
    MANAGER_FULL named a capacity limit no code enforces, and TIMEOUT a
    scheduling deadline the synchronous manager cannot miss, so both read as
    implemented behaviour to anyone extending the policy layer. A reason belongs
    here once something gives it.
    """

    CONFLICT         = auto()   # tile-time conflict with existing reservation
    INVALID_REQUEST  = auto()   # malformed trajectory or no route registered
