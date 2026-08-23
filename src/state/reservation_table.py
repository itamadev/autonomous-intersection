from __future__ import annotations
import threading
from typing import Dict, List, Optional, Set
from src.state.tile_time_pair import TileTimePair


class ReservationTable:
    """
    Ground truth for conflict detection at a single intersection.

    Maps (tile_id, timestep) → vehicle_id.
    Thread-safe: all mutations are protected by a reentrant lock,
    allowing a single thread to acquire the lock multiple times
    (e.g. during grant + cleanup in one call).
    """

    def __init__(self) -> None:
        self._table: Dict[TileTimePair, str] = {}
        self._vehicle_slots: Dict[str, Set[TileTimePair]] = {}
        self._lock = threading.RLock()

    # ------------------------------------------------------------------
    # Queries
    # ------------------------------------------------------------------

    def is_slot_free(self, pair: TileTimePair) -> bool:
        with self._lock:
            return pair not in self._table

    def find_conflict(self, trajectory: List[TileTimePair]) -> Optional[TileTimePair]:
        """Return the first conflicting TileTimePair, or None if all slots are free."""
        with self._lock:
            for pair in trajectory:
                if pair in self._table:
                    return pair
        return None

    def owner(self, pair: TileTimePair) -> Optional[str]:
        with self._lock:
            return self._table.get(pair)

    # ------------------------------------------------------------------
    # Mutations
    # ------------------------------------------------------------------

    def reserve(self, vehicle_id: str, trajectory: List[TileTimePair]) -> None:
        """
        Atomically reserve all slots for vehicle_id.
        Raises RuntimeError if any slot is already taken (caller must
        check find_conflict first within the same lock context).
        """
        with self._lock:
            conflict = self.find_conflict(trajectory)
            if conflict:
                raise RuntimeError(
                    f"Slot {conflict} already reserved by "
                    f"'{self._table[conflict]}' — cannot reserve for '{vehicle_id}'."
                )
            for pair in trajectory:
                self._table[pair] = vehicle_id
            self._vehicle_slots.setdefault(vehicle_id, set()).update(trajectory)

    def reserve_displacing(
        self, vehicle_id: str, trajectory: List[TileTimePair],
        displaced_ids: List[str],
    ) -> None:
        """
        Reserve for vehicle_id, freeing the displaced vehicles' slots first.

        All or nothing: if the reservation cannot be made, every displaced
        vehicle keeps what it held and RuntimeError is raised, exactly as
        reserve() would.

        Releasing and reserving as two calls could not offer that. The
        reservation has to come second — the tiles being taken over are the
        displaced vehicles' own, so reserving first would always conflict — and
        a failure in between left the displaced vehicles stripped of their
        reservations in favour of a grant that was never issued. They would
        drive on holding nothing while the requester was denied.
        """
        with self._lock:
            surrendered = {
                displaced: self._vehicle_slots.get(displaced, set()).copy()
                for displaced in displaced_ids
            }
            for slots in surrendered.values():
                for pair in slots:
                    self._table.pop(pair, None)
            for displaced in surrendered:
                self._vehicle_slots.pop(displaced, None)

            try:
                self.reserve(vehicle_id, trajectory)
            except RuntimeError:
                for displaced, slots in surrendered.items():
                    for pair in slots:
                        self._table[pair] = displaced
                    if slots:
                        self._vehicle_slots[displaced] = slots
                raise

    def release(self, vehicle_id: str) -> int:
        """Free all slots held by vehicle_id. Returns number of slots freed."""
        with self._lock:
            slots = self._vehicle_slots.pop(vehicle_id, set())
            for pair in slots:
                self._table.pop(pair, None)
            return len(slots)

    def release_expired(self, current_timestep: int) -> int:
        """
        Purge all slots whose timestep is in the past. Returns count freed.

        A vehicle left holding no slots is dropped from the index entirely.
        Keeping its empty entry would make vehicles() report vehicles that hold
        nothing, and would grow the index without bound over a long run, since
        nothing else ever removes an entry that release() did not.
        """
        with self._lock:
            expired = [p for p in self._table if p.timestep < current_timestep]
            touched = set()
            for pair in expired:
                vehicle_id = self._table.pop(pair)
                self._vehicle_slots.get(vehicle_id, set()).discard(pair)
                touched.add(vehicle_id)

            for vehicle_id in touched:
                if not self._vehicle_slots.get(vehicle_id):
                    self._vehicle_slots.pop(vehicle_id, None)
            return len(expired)

    def clear(self) -> None:
        """Drop every reservation. Used when resetting between scenario runs."""
        with self._lock:
            self._table.clear()
            self._vehicle_slots.clear()

    # ------------------------------------------------------------------
    # Diagnostics
    # ------------------------------------------------------------------

    def occupancy(self) -> int:
        with self._lock:
            return len(self._table)

    def vehicles(self) -> List[str]:
        with self._lock:
            return list(self._vehicle_slots.keys())

    def __repr__(self) -> str:
        return f"ReservationTable(slots={self.occupancy()}, vehicles={len(self._vehicle_slots)})"
