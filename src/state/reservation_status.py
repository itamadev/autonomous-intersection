"""States a vehicle passes through while negotiating a junction."""
from __future__ import annotations

from enum import Enum, auto


class ReservationStatus(Enum):
    IDLE        = auto()    # no intersection nearby
    REQUESTING  = auto()    # request sent, awaiting response
    GRANTED     = auto()    # traversing under a confirmed grant
    DENIED      = auto()    # request denied, decelerating / retrying
    CLEARING    = auto()    # inside intersection, completing traversal
