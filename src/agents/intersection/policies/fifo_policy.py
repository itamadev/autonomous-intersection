from __future__ import annotations
from typing import Union
from src.agents.intersection.i_scheduling_policy import ISchedulingPolicy
from src.agents.intersection.conflict_detector import ConflictDetector
from src.protocol.deny_reason import DenyReason
from src.protocol.reservation_deny import ReservationDeny
from src.protocol.reservation_grant import ReservationGrant
from src.protocol.reservation_request import ReservationRequest
from src.state.reservation_table import ReservationTable

_DEFAULT_RETRY_BUFFER_SECONDS = 1.0


class FIFOPolicy(ISchedulingPolicy):
    """
    First-Come, First-Served scheduling.

    The simplest valid policy and the primary baseline for comparison.
    Grants the request if no tile-time conflict exists; denies otherwise.
    No priority differentiation between vehicle types.
    """

    def __init__(
        self, retry_buffer_seconds: float = _DEFAULT_RETRY_BUFFER_SECONDS
    ) -> None:
        """
        Args:
            retry_buffer_seconds: How far past a vehicle's requested arrival to
                                  put its retry window when the slot is taken.
                                  Configurable because it trades responsiveness
                                  against request churn.
        """
        if retry_buffer_seconds <= 0:
            raise ValueError(
                f"retry_buffer_seconds must be positive, got {retry_buffer_seconds}."
            )
        self._detector = ConflictDetector()
        self._retry_buffer_seconds = retry_buffer_seconds

    def evaluate(
        self,
        request: ReservationRequest,
        table: ReservationTable,
        current_time: float,
    ) -> Union[ReservationGrant, ReservationDeny]:

        conflict = self._detector.find_first_conflict(request.trajectory, table)

        if conflict is None:
            # Build a flat speed profile: maintain arrival speed through intersection
            speed_profile = [request.speed] * len(request.trajectory)
            return ReservationGrant(
                vehicle_id=request.vehicle_id,
                request_id=request.request_id,
                confirmed_arrival_time=request.arrival_time,
                speed_profile=speed_profile,
                reserved_tiles=request.trajectory,
            )

        conflicting_pair, blocking_vehicle = conflict
        earliest_retry = request.arrival_time + self._retry_buffer_seconds
        return ReservationDeny(
            vehicle_id=request.vehicle_id,
            request_id=request.request_id,
            reason=DenyReason.CONFLICT,
            earliest_retry_time=earliest_retry,
        )
