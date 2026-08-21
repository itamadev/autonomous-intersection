from __future__ import annotations
from typing import List, Optional, Tuple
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

    def has_conflict(
        self,
        trajectory: List[TileTimePair],
        table: ReservationTable,
    ) -> bool:
        return self.find_first_conflict(trajectory, table) is not None

    def all_conflicts(
        self,
        trajectory: List[TileTimePair],
        table: ReservationTable,
    ) -> List[Tuple[TileTimePair, str]]:
        """Return every conflicting (pair, owner) — useful for diagnostics."""
        return [
            (pair, table.owner(pair))
            for pair in trajectory
            if table.owner(pair) is not None
        ]
