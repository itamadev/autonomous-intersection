"""
States a vehicle passes through while negotiating a junction.

There is no pending state. A manager answers within the tick the request is
made, so no vehicle is ever observably waiting for a reply: a REQUESTING
member existed and was compared against in the agent's FSM, but nothing
anywhere assigned it, and that branch could never run.
"""
from __future__ import annotations

from enum import Enum, auto


class ReservationStatus(Enum):
    IDLE        = auto()    # no intersection nearby
    GRANTED     = auto()    # traversing under a confirmed grant
    DENIED      = auto()    # request denied, decelerating / retrying
    CLEARING    = auto()    # inside intersection, completing traversal
