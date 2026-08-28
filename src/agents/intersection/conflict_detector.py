from __future__ import annotations
from typing import List, Optional, Set, Tuple
from src.state.tile_time_pair import TileTimePair
from src.state.reservation_table import ReservationTable


class ConflictDetector:
    """
    Checks a proposed trajectory against the reservation table.

    Kept separate from IntersectionManager (Single Responsibility):
    the manager orchestrates; the detector only answers conflict queries.

    Both queries take the requester's id and exclude it. A vehicle re-planning
    its crossing is not blocked by the reservation it already holds, and that
    rule has to be the same for every policy: while only PriorityPolicy applied
    it, the two policies that ISchedulingPolicy documents as substitutable gave
    different answers to the same request.
    """

    def find_first_conflict(
        self,
        trajectory: List[TileTimePair],
        table: ReservationTable,
        ignore_vehicle_id: Optional[str] = None,
    ) -> Optional[Tuple[TileTimePair, str]]:
        """
        Returns the first (TileTimePair, blocking_vehicle_id) conflict,
        or None if the trajectory is entirely free.
        """
        return table.find_conflicting_slot(trajectory, ignore_vehicle_id)

    def conflicting_owners(
        self,
        trajectory: List[TileTimePair],
        table: ReservationTable,
        ignore_vehicle_id: Optional[str] = None,
    ) -> Set[str]:
        """
        Every vehicle currently holding a slot this trajectory wants.

        find_first_conflict answers "may I go?", which is all a first-come
        policy needs. A pre-empting policy has to know the full set before it
        can decide whether displacing them is permitted — stopping at the first
        conflict could displace one vehicle and still be blocked by another.
        """
        return table.owners_along(trajectory, ignore_vehicle_id)
