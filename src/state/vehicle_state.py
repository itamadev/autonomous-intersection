from __future__ import annotations
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Optional


class ReservationStatus(Enum):
    IDLE        = auto()    # no intersection nearby
    REQUESTING  = auto()    # request sent, awaiting response
    GRANTED     = auto()    # traversing under a confirmed grant
    DENIED      = auto()    # request denied, decelerating / retrying
    CLEARING    = auto()    # inside intersection, completing traversal


@dataclass
class VehicleState:
    """
    Snapshot of a single vehicle's state at a given simulation tick.
    Refreshed each tick by WorldStateProvider from the simulator.
    """
    vehicle_id: str
    x: float                        # world position (metres)
    y: float
    z: float
    speed: float                    # m/s
    heading: float                  # degrees, 0 = North
    reservation_status: ReservationStatus = ReservationStatus.IDLE
    current_request_id: Optional[str] = None
    target_intersection_id: Optional[str] = None
    late_arrival_delta: float = 0.0     # seconds ahead/behind confirmed slot
    tick: int = 0
    road_id: str = ""               # SUMO edge id; ":<junction>_n_m" inside a junction

    @property
    def is_approaching(self) -> bool:
        return self.reservation_status in (
            ReservationStatus.REQUESTING,
            ReservationStatus.DENIED,
        )

    @property
    def is_inside(self) -> bool:
        return self.reservation_status == ReservationStatus.CLEARING

    @property
    def is_in_junction(self) -> bool:
        """
        True while the vehicle occupies a junction's internal road.

        SUMO names the internal lanes inside a junction ``:<junction_id>_<n>_<m>``
        — the leading colon is the marker. Reading it from the cached state costs
        no extra simulator call, and the transition off a ``:`` road is the exact
        moment the simulator considers the junction cleared.
        """
        return self.road_id.startswith(":")
