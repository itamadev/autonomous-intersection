from __future__ import annotations
import heapq
import threading
from typing import Dict, List, Optional, Set, Tuple
from src.state.tile_time_pair import TileTimePair


class ReservationTable:
    """
    Ground truth for conflict detection at a single intersection.

    Maps (tile_id, timestep) → vehicle_id.
    Thread-safe: all mutations are protected by a reentrant lock,
    allowing a single thread to acquire the lock multiple times
    (e.g. during grant + cleanup in one call).

    Two indexes are kept alongside that map, because both are read far more
    often than the map is written: which slots each vehicle holds (for release),
    and which slots fall on each timestep (for expiry). Every write goes through
    _occupy/_vacate so the three cannot drift apart.
    """

    def __init__(self) -> None:
        self._table: Dict[TileTimePair, str] = {}
        self._vehicle_slots: Dict[str, Set[TileTimePair]] = {}
        # Slots grouped by the tick they fall on, with a min-heap of the ticks
        # in use. Expiry then costs what it frees rather than what is stored:
        # scanning the whole table each tick, at every manager, was hundreds of
        # millions of comparisons per scenario to find the handful of keys that
        # had just run out — and it grew with demand.
        self._by_timestep: Dict[int, Set[TileTimePair]] = {}
        self._timesteps: List[int] = []
        self._lock = threading.RLock()

    # ------------------------------------------------------------------
    # Index maintenance
    # ------------------------------------------------------------------

    def _occupy(self, pair: TileTimePair, vehicle_id: str) -> None:
        """Record one slot in the table and in the timestep index."""
        self._table[pair] = vehicle_id
        bucket = self._by_timestep.get(pair.timestep)
        if bucket is None:
            self._by_timestep[pair.timestep] = {pair}
            heapq.heappush(self._timesteps, pair.timestep)
        else:
            bucket.add(pair)

    def _vacate(self, pair: TileTimePair) -> None:
        """
        Drop one slot from the table and from the timestep index.

        An emptied bucket is kept, not deleted. It is what tells _occupy the tick
        is already on the heap: deleting it meant every re-reservation of that
        tick pushed a duplicate, and a denied vehicle re-requests each retry
        window over a window tens of ticks wide. release_expired removes the
        bucket and its single heap entry together once the clock passes it.
        """
        self._table.pop(pair, None)
        bucket = self._by_timestep.get(pair.timestep)
        if bucket is not None:
            bucket.discard(pair)

    # ------------------------------------------------------------------
    # Queries
    # ------------------------------------------------------------------

    def find_conflict(
        self,
        trajectory: List[TileTimePair],
        ignore_vehicle_id: Optional[str] = None,
    ) -> Optional[TileTimePair]:
        """
        Return the first conflicting TileTimePair, or None if all slots are free.

        Slots already held by ignore_vehicle_id do not count. A vehicle that
        re-plans its crossing is not blocked by its own reservation, and
        treating it as blocked made re-planning impossible: PriorityPolicy
        deliberately excluded the requester from its conflict set, and this
        overruled it with a RuntimeError the manager turned into a deny.
        """
        with self._lock:
            for pair in trajectory:
                holder = self._table.get(pair)
                if holder is not None and holder != ignore_vehicle_id:
                    return pair
        return None

    def find_conflicting_slot(
        self,
        trajectory: List[TileTimePair],
        ignore_vehicle_id: Optional[str] = None,
    ) -> Optional[Tuple[TileTimePair, str]]:
        """
        The first taken slot on this trajectory and who holds it, or None.

        One pass under one lock. Finding the slot and then asking who owns it
        took the lock twice, and a release landing between the two turned a real
        conflict into 'no conflict' — which a first-come policy answers with a
        grant over a trajectory that was occupied when it was checked.
        """
        with self._lock:
            for pair in trajectory:
                holder = self._table.get(pair)
                if holder is not None and holder != ignore_vehicle_id:
                    return pair, holder
        return None

    def owner(self, pair: TileTimePair) -> Optional[str]:
        with self._lock:
            return self._table.get(pair)

    def owners_along(
        self,
        trajectory: List[TileTimePair],
        ignore_vehicle_id: Optional[str] = None,
    ) -> Set[str]:
        """
        Every vehicle holding a slot this trajectory wants, the requester aside.

        One pass under one lock. Asking the table per pair took the lock once
        per TileTimePair — hundreds of round-trips for a single live
        trajectory — to answer a question the table can answer in a single scan.
        """
        with self._lock:
            owners = {
                holder for pair in trajectory
                if (holder := self._table.get(pair)) is not None
            }
        owners.discard(ignore_vehicle_id)
        return owners

    def holds(self, vehicle_id: str) -> bool:
        """Whether this vehicle currently holds any slot."""
        with self._lock:
            return bool(self._vehicle_slots.get(vehicle_id))

    # ------------------------------------------------------------------
    # Mutations
    # ------------------------------------------------------------------

    def reserve(self, vehicle_id: str, trajectory: List[TileTimePair]) -> None:
        """
        Atomically reserve all slots for vehicle_id, replacing anything it
        already holds.

        Raises RuntimeError if any slot is already taken by *another* vehicle
        (caller must check find_conflict first within the same lock context).
        """
        with self._lock:
            conflict = self.find_conflict(trajectory, ignore_vehicle_id=vehicle_id)
            if conflict:
                raise RuntimeError(
                    f"Slot {conflict} already reserved by "
                    f"'{self._table[conflict]}' — cannot reserve for '{vehicle_id}'."
                )
            # A vehicle holds one reservation at a time, so a new one replaces
            # the old rather than accumulating on top of it. Released only after
            # the conflict check has passed: nothing below can raise, so a
            # refused reservation still leaves the previous one standing.
            self.release(vehicle_id)
            for pair in trajectory:
                self._occupy(pair, vehicle_id)
            self._vehicle_slots[vehicle_id] = set(trajectory)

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
                    self._vacate(pair)
            for displaced in surrendered:
                self._vehicle_slots.pop(displaced, None)

            try:
                self.reserve(vehicle_id, trajectory)
            except RuntimeError:
                for displaced, slots in surrendered.items():
                    for pair in slots:
                        self._occupy(pair, displaced)
                    if slots:
                        self._vehicle_slots[displaced] = slots
                raise

    def release(self, vehicle_id: str) -> int:
        """Free all slots held by vehicle_id. Returns number of slots freed."""
        with self._lock:
            slots = self._vehicle_slots.pop(vehicle_id, set())
            for pair in slots:
                self._vacate(pair)
            return len(slots)

    def release_expired(self, current_timestep: int) -> int:
        """
        Purge all slots whose timestep is in the past. Returns count freed.

        A vehicle left holding no slots is dropped from the index entirely.
        Keeping its empty entry would make vehicles() report vehicles that hold
        nothing, and would grow the index without bound over a long run, since
        nothing else ever removes an entry that release() did not.

        Driven by the timestep index rather than by a scan of the whole table,
        so the cost is what expires and not what is held. A tick already emptied
        by release() leaves its entry on the heap; it is popped, found to have no
        bucket, and skipped.
        """
        with self._lock:
            touched: Set[str] = set()
            freed = 0
            while self._timesteps and self._timesteps[0] < current_timestep:
                timestep = heapq.heappop(self._timesteps)
                for pair in self._by_timestep.pop(timestep, ()):
                    vehicle_id = self._table.pop(pair, None)
                    if vehicle_id is None:
                        continue
                    self._vehicle_slots.get(vehicle_id, set()).discard(pair)
                    touched.add(vehicle_id)
                    freed += 1

            for vehicle_id in touched:
                if not self._vehicle_slots.get(vehicle_id):
                    self._vehicle_slots.pop(vehicle_id, None)
            return freed

    def clear(self) -> None:
        """Drop every reservation. Used when resetting between scenario runs."""
        with self._lock:
            self._table.clear()
            self._vehicle_slots.clear()
            self._by_timestep.clear()
            self._timesteps.clear()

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
