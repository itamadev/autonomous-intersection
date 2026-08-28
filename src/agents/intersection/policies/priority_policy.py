"""Scheduling policy that lets emergency traffic pre-empt ordinary traffic."""
from __future__ import annotations

from typing import Dict, Set, Union

from src.agents.intersection.conflict_detector import ConflictDetector
from src.agents.intersection.i_scheduling_policy import ISchedulingPolicy
from src.protocol.deny_reason import DenyReason
from src.protocol.reservation_deny import ReservationDeny
from src.protocol.reservation_grant import (
    ReservationGrant,
    flat_speed_profile,
)
from src.protocol.reservation_request import ReservationRequest
from src.protocol.vehicle_priority import VehiclePriority
from src.state.reservation_table import ReservationTable

_DEFAULT_RETRY_BUFFER_SECONDS = 1.0


class PriorityPolicy(ISchedulingPolicy):
    """
    First-come, first-served, except that emergency traffic may displace
    reservations already held by ordinary traffic.

    Decision table for a request that conflicts with existing reservations:

    | Requester | Conflicts held by            | Outcome                      |
    |-----------|------------------------------|------------------------------|
    | NORMAL    | anything                     | deny, retry after the buffer |
    | EMERGENCY | NORMAL, none of them crossing| grant, displacing them       |
    | EMERGENCY | any other EMERGENCY          | deny, retry after the buffer |
    | EMERGENCY | anyone already in the junction | deny, retry after the buffer |

    Two decisions are worth stating explicitly.

    **The policy names who is displaced; it does not displace them.** A policy
    is handed the reservation table to read, not to rewrite: releasing tiles
    from inside evaluate() would break the contract that keeps policies
    interchangeable, and would leave the manager counting a grant whose
    displacement it never saw and so can never tell anyone about. The grant
    carries preempted_vehicle_ids, and the manager performs the release and
    notifies the vehicles.

    **An emergency vehicle never pre-empts another.** Displacing a peer buys
    nothing — the displaced ambulance simply re-requests and may displace the
    first in turn, so two emergency vehicles could trade the same slot
    indefinitely while neither crosses. Ranking them first-come instead
    guarantees one of them proceeds.

    Substitutable for FIFOPolicy (Liskov): with no emergency traffic present,
    every decision this policy makes is the one FIFOPolicy would have made.
    """

    def __init__(
        self, retry_buffer_seconds: float = _DEFAULT_RETRY_BUFFER_SECONDS
    ) -> None:
        """
        Args:
            retry_buffer_seconds: How far past a vehicle's requested arrival to
                                  wait before asking again after a refusal.
        """
        if retry_buffer_seconds <= 0:
            raise ValueError(
                f"retry_buffer_seconds must be positive, got {retry_buffer_seconds}."
            )
        self._detector = ConflictDetector()
        self._retry_buffer_seconds = retry_buffer_seconds
        # Priority of every vehicle this policy has granted. The reservation
        # table stores who holds a slot, not how strong their claim was, and
        # deciding a pre-emption needs both.
        self._granted_priority: Dict[str, VehiclePriority] = {}
        # Vehicles that have entered the junction. They cannot yield, so their
        # reservations are not available to anyone regardless of priority.
        self._committed: Set[str] = set()

    def evaluate(
        self,
        request: ReservationRequest,
        table: ReservationTable,
        current_time: float,
    ) -> Union[ReservationGrant, ReservationDeny]:
        # The requester is excluded by the detector: its own held tiles are
        # not an obstacle to re-planning the same crossing.
        blockers = self._detector.conflicting_owners(
            request.trajectory, table, ignore_vehicle_id=request.vehicle_id
        )

        if not blockers:
            return self._grant(request)

        if not self._may_preempt_all(request.priority, blockers):
            return self._deny(request, current_time)

        return self._grant(request, preempted=sorted(blockers))

    def mark_committed(self, vehicle_id: str) -> None:
        """Note that a vehicle is crossing and can no longer give way."""
        self._committed.add(vehicle_id)

    def is_committed(self, vehicle_id: str) -> bool:
        """Whether this vehicle is crossing and can no longer give way."""
        return vehicle_id in self._committed

    def reset(self) -> None:
        """Forget every remembered priority before a new scenario."""
        self._granted_priority.clear()
        self._committed.clear()

    def forget(self, vehicle_id: str) -> None:
        """
        Drop a vehicle's remembered priority once it no longer holds anything.

        Called by the manager on clearance and on release. Without it the map
        would grow for the whole run, and a vehicle id reused across scenarios
        could be judged on a stale claim.
        """
        self._granted_priority.pop(vehicle_id, None)
        self._committed.discard(vehicle_id)

    # ------------------------------------------------------------------
    # Internal
    # ------------------------------------------------------------------

    def _may_preempt_all(
        self, requester: VehiclePriority, blockers: set
    ) -> bool:
        """Whether the requester outranks every vehicle standing in its way."""
        if blockers & self._committed:
            # A vehicle already in the junction cannot stop, so its space is
            # not available to give away at any priority.
            return False
        return all(
            requester.outranks(self._priority_of(blocker)) for blocker in blockers
        )

    def _priority_of(self, vehicle_id: str) -> VehiclePriority:
        """
        Priority a holder was granted at.

        Unknown holders are treated as EMERGENCY rather than NORMAL: a vehicle
        this policy has no record of must not be displaced on the strength of an
        assumption. Refusing is recoverable — the requester retries — whereas
        wrongly displacing a vehicle that is already committed to the junction
        is not.
        """
        return self._granted_priority.get(vehicle_id, VehiclePriority.EMERGENCY)

    def _grant(
        self, request: ReservationRequest, preempted: list | None = None
    ) -> ReservationGrant:
        self._granted_priority[request.vehicle_id] = request.priority
        # The displaced vehicles' priorities stay recorded here. Evaluating is
        # a proposal, not a fact: the manager may still fail to reserve, and it
        # calls forget() on each displaced vehicle once the displacement is
        # real. Dropping them here as well meant a failed reservation left them
        # holding their tiles with their claim forgotten, so the next request
        # judged them by _priority_of's unknown-holder rule instead of what they
        # were actually granted.
        return ReservationGrant(
            vehicle_id=request.vehicle_id,
            request_id=request.request_id,
            confirmed_arrival_time=request.arrival_time,
            speed_profile=flat_speed_profile(
                request.speed, request.trajectory, request.arrival_timestep
            ),
            reserved_tiles=request.trajectory,
            preempted_vehicle_ids=list(preempted or ()),
        )

    def _deny(
        self, request: ReservationRequest, current_time: float
    ) -> ReservationDeny:
        return ReservationDeny(
            vehicle_id=request.vehicle_id,
            request_id=request.request_id,
            reason=DenyReason.CONFLICT,
            # Measured from now, not from the predicted arrival. Anchoring it
            # to the arrival made the deadband travel_time + buffer, so a
            # vehicle refused 50 m out sat DENIED for nearly nine seconds on a
            # configured buffer of one — and one refused at the line retried
            # after one. The buffer is how long to wait before asking again.
            earliest_retry_time=current_time + self._retry_buffer_seconds,
        )
