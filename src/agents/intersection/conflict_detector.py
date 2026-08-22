from __future__ import annotations
from typing import List, Optional, Set, Tuple
from src.state.tile_time_pair import TileTimePair
from src.state.reservation_table import ReservationTable


class ConflictDetector:
    """
    Checks a proposed trajectory against the reservation table.

    Kept separate from IntersectionManager (Single Responsibility):
    the manager orchestrates; the detector only answers conflict queries.
    """

    def find_first_conflict(
        self,
        trajectory: List[TileTimePair],
        table: ReservationTable,
    ) -> Optional[Tuple[TileTimePair, str]]:
        """
        Returns the first (TileTimePair, blocking_vehicle_id) conflict,
        or None if the trajectory is entirely free.
        """
        for pair in trajectory:
            owner = table.owner(pair)
            if owner is not None:
                return (pair, owner)
        return None

    def conflicting_owners(
        self,
        trajectory: List[TileTimePair],
        table: ReservationTable,
    ) -> Set[str]:
        """
        Every vehicle currently holding a slot this trajectory wants.

        find_first_conflict answers "may I go?", which is all a first-come
        policy needs. A pre-empting policy has to know the full set before it
        can decide whether displacing them is permitted — stopping at the first
        conflict could displace one vehicle and still be blocked by another.
        """
        owners = {table.owner(pair) for pair in trajectory}
        owners.discard(None)
        return owners

    def has_conflict(
        self,
        trajectory: List[TileTimePair],
        table: ReservationTable,
    ) -> bool:
        return self.find_first_conflict(trajectory, table) is not None
