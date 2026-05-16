from __future__ import annotations
from typing import Dict, List, Union
from .i_scheduling_policy import ISchedulingPolicy
from .conflict_detector import ConflictDetector
from ...protocol import (
    ReservationRequest, ReservationGrant,
    ReservationDeny, ReservationCancel, DenyReason,
)
from ...state import ReservationTable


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
    """

    def __init__(
        self,
        intersection_id: str,
        policy: ISchedulingPolicy,
    ) -> None:
        self.intersection_id = intersection_id
        self._policy = policy
        self._table = ReservationTable()
        self._grants: Dict[str, ReservationGrant] = {}   # request_id → grant
        self._deny_count: int = 0
        self._grant_count: int = 0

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
        result = self._policy.evaluate(request, self._table, current_time)

        if isinstance(result, ReservationGrant):
            try:
                self._table.reserve(request.vehicle_id, request.trajectory)
                result.intersection_id = self.intersection_id
                self._grants[request.request_id] = result
                self._grant_count += 1
            except RuntimeError:
                # Race condition: tile taken between evaluate() and reserve()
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
        self._grants.pop(cancel.request_id, None)
        return self._table.release(cancel.vehicle_id)

    def on_vehicle_cleared(self, vehicle_id: str) -> int:
        """Call when a vehicle has fully exited the intersection."""
        return self._table.release(vehicle_id)

    # ------------------------------------------------------------------
    # Tick maintenance
    # ------------------------------------------------------------------

    def tick(self, current_timestep: int) -> int:
        """Purge expired reservations. Returns count of freed slots."""
        return self._table.release_expired(current_timestep)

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
