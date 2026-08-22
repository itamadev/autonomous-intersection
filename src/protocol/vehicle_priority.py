"""Priority classes a vehicle can hold when negotiating passage."""
from __future__ import annotations

from enum import IntEnum


class VehiclePriority(IntEnum):
    """
    How strong a claim a vehicle has on intersection space.

    An IntEnum rather than a plain Enum so priorities compare directly: a
    scheduling policy asks whether one claim outranks another, and ordering is
    the whole meaning of the type.

    NORMAL:    ordinary traffic, scheduled first-come first-served.
    EMERGENCY: ambulances and fire appliances, which may pre-empt reservations
               already held by NORMAL traffic.
    """

    NORMAL = 0
    EMERGENCY = 100

    def outranks(self, other: "VehiclePriority") -> bool:
        """Whether this priority may pre-empt a reservation held at `other`."""
        return self > other
