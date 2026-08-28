from __future__ import annotations
import threading
from typing import List, Union
from src.agents.intersection.i_scheduling_policy import ISchedulingPolicy
from src.protocol.deny_reason import DenyReason
from src.protocol.reservation_cancel import ReservationCancel
from src.protocol.reservation_deny import ReservationDeny
from src.protocol.reservation_grant import ReservationGrant
from src.protocol.reservation_request import ReservationRequest
from src.state.reservation_table import ReservationTable


class IntersectionManager:
    """
    Central scheduler for a single intersection.

    Responsibilities:
      - Accept / reject ReservationRequests via the injected ISchedulingPolicy
      - Maintain the ReservationTable
      - Process cancellations and release tiles promptly
      - Purge stale reservations each tick

    The scheduling algorithm is fully swappable (Open/Closed principle):
    pass a different ISchedulingPolicy at construction time.

    Thread-safe, to the same standard as the ReservationTable it owns. The table
    protects every mutation with a lock, but the manager's own state — the
    displacement record and the grant and denial counters — sat outside it, so
    the guarantee the class appeared to offer was only half true: two threads
    calling handle_request concurrently, the arrangement the table's lock exists
    to support, could lose counts to a read-modify-write race. One lock covers
    the whole request, so the policy's per-vehicle records are protected too.
    """

    def __init__(
        self,
        intersection_id: str,
        policy: ISchedulingPolicy,
    ) -> None:
        self.intersection_id = intersection_id
        self._policy = policy
        self._table = ReservationTable()
        self._deny_count: int = 0
        self._grant_count: int = 0
        self._preempted: List[str] = []
        # Reentrant, because handle_request holds it across calls that take the
        # table's own lock, and because the release helpers are reachable both
        # directly and from inside a request.
        self._lock = threading.RLock()

    # ------------------------------------------------------------------
    # Core protocol handling
    # ------------------------------------------------------------------

    def handle_request(
        self,
        request: ReservationRequest,
        current_time: float,
    ) -> Union[ReservationGrant, ReservationDeny]:
        """
        Evaluate the request and, if granted, atomically reserve the tiles.
        Returns either a ReservationGrant or ReservationDeny.
        """
        with self._lock:
            return self._handle_request(request, current_time)

    def _handle_request(
        self,
        request: ReservationRequest,
        current_time: float,
    ) -> Union[ReservationGrant, ReservationDeny]:
        result = self._policy.evaluate(request, self._table, current_time)

        if isinstance(result, ReservationGrant):
            try:
                # Displacement and reservation succeed or fail together. Freeing
                # the displaced vehicles' tiles first is unavoidable — they are
                # the tiles being taken over — but if the reservation then fails,
                # they must get them back: otherwise the requester is denied
                # while the vehicles it displaced drive on holding nothing.
                self._table.reserve_displacing(
                    request.vehicle_id,
                    request.trajectory,
                    result.preempted_vehicle_ids,
                )

                # Only now is the displacement real, so only now is it recorded.
                # Told to the caller because a vehicle whose reservation vanished
                # without notice would keep driving on a grant it no longer
                # holds, straight into the space just given away.
                for displaced in result.preempted_vehicle_ids:
                    self._policy.forget(displaced)
                    self._preempted.append(displaced)

                result.intersection_id = self.intersection_id
                self._grant_count += 1
            except RuntimeError:
                # Race condition: tile taken between evaluate() and reserve().
                # The policy recorded this grant while proposing it, so that
                # record has to go too — otherwise a request that was denied
                # leaves the requester remembered as a reservation holder.
                #
                # Any earlier reservation goes with it. The requester is told
                # DENIED, and a denied vehicle drops the grant it was holding —
                # so tiles left reserved here belong to a vehicle that no longer
                # believes it has them, and nothing can free them until they
                # expire. A vehicle only re-requests while IDLE, so it is not
                # crossing and the reservation is safe to take back.
                #
                # Unless it has committed to the junction: it cannot stop, so
                # its record and its tiles both stand whatever its request did.
                if not self._policy.is_committed(request.vehicle_id):
                    self._release_vehicle(request.vehicle_id)
                self._deny_count += 1
                return ReservationDeny(
                    vehicle_id=request.vehicle_id,
                    request_id=request.request_id,
                    reason=DenyReason.CONFLICT,
                    earliest_retry_time=current_time + 1.0,
                    intersection_id=self.intersection_id,
                )
        else:
            result.intersection_id = self.intersection_id
            self._deny_count += 1

        return result

    def handle_cancel(self, cancel: ReservationCancel) -> int:
        """Free reserved tiles and return the number of slots released."""
        return self._release_vehicle(cancel.vehicle_id)

    def on_vehicle_cleared(self, vehicle_id: str) -> int:
        """Call when a vehicle has fully exited the intersection."""
        return self._release_vehicle(vehicle_id)

    def mark_committed(self, vehicle_id: str) -> None:
        """
        Record that a vehicle has entered the junction and can no longer yield.

        A reservation held by a vehicle already crossing must not be handed to
        anyone else: the holder cannot stop, so releasing its tiles would put
        two vehicles in the same space.
        """
        with self._lock:
            self._policy.mark_committed(vehicle_id)

    def drain_preemptions(self) -> List[str]:
        """
        Vehicles displaced since this was last called, and clear the record.

        Drained rather than accumulated so each displacement is delivered once.
        The caller is responsible for telling those vehicles; until it does,
        they still believe they hold a grant.
        """
        with self._lock:
            displaced, self._preempted = self._preempted, []
        return displaced

    def _release_vehicle(self, vehicle_id: str) -> int:
        """Free a vehicle's slots and drop whatever the policy remembered of it."""
        with self._lock:
            self._policy.forget(vehicle_id)
            return self._table.release(vehicle_id)

    # ------------------------------------------------------------------
    # Tick maintenance
    # ------------------------------------------------------------------

    def tick(self, current_timestep: int) -> int:
        """Purge expired reservations. Returns count of freed slots."""
        return self._table.release_expired(current_timestep)

    def reset(self) -> None:
        """
        Clear all reservations and diagnostic counters for a fresh scenario.

        Grant and denial counts are per-scenario measurements. Without this they
        accumulate over every run in the process, so denial_rate reports a
        lifetime average instead of the run just finished.
        """
        with self._lock:
            self._table.clear()
            self._preempted.clear()
            self._policy.reset()
            self._grant_count = 0
            self._deny_count = 0

    # ------------------------------------------------------------------
    # Diagnostics
    # ------------------------------------------------------------------

    @property
    def grant_count(self) -> int:
        return self._grant_count

    @property
    def deny_count(self) -> int:
        return self._deny_count

    @property
    def denial_rate(self) -> float:
        total = self._grant_count + self._deny_count
        return self._deny_count / total if total > 0 else 0.0

    def active_reservations(self) -> List[str]:
        return self._table.vehicles()

    def __repr__(self) -> str:
        return (
            f"IntersectionManager(id={self.intersection_id!r}, "
            f"grants={self._grant_count}, denials={self._deny_count})"
        )
