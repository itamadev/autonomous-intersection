from __future__ import annotations
from typing import List
from src.protocol.reservation_cancel import ReservationCancel
from src.protocol.reservation_deny import ReservationDeny
from src.protocol.reservation_grant import ReservationGrant
from src.analytics.deny_event import DenyEvent
from src.analytics.grant_event import GrantEvent
from src.analytics.throughput_snapshot import ThroughputSnapshot


class DataCollector:
    """
    Observer that records all protocol events.

    Agents and managers call notify_* methods — the collector
    stores events for MetricsAggregator to process after each scenario run.
    Follows the Observer pattern: decoupled from agents, zero impact on logic.
    """

    def __init__(self) -> None:
        self.grants: List[GrantEvent] = []
        self.denials: List[DenyEvent] = []
        self.cancellations: List[ReservationCancel] = []
        self.throughput_snapshots: List[ThroughputSnapshot] = []
        self.collisions: int = 0
        # vehicle_id → sim_time of its first request for the current approach
        self._first_request_times: dict[str, float] = {}

    def notify_request(self, vehicle_id: str, sim_time: float) -> None:
        """
        Call when a ReservationRequest is sent.

        Only the *first* request of an approach is recorded. A denied vehicle
        retries every retry window until it is granted, and the wait that
        matters is the whole negotiation, not the last attempt of it — measuring
        from the latest request would report zero for every vehicle, since a
        request and its response are resolved within a single tick.
        """
        self._first_request_times.setdefault(vehicle_id, sim_time)

    def notify_grant(self, grant: ReservationGrant, sim_time: float) -> None:
        # Closing the vehicle's negotiation: the next approach starts a new wait.
        wait = sim_time - self._first_request_times.pop(grant.vehicle_id, sim_time)
        self.grants.append(GrantEvent(
            vehicle_id=grant.vehicle_id,
            intersection_id=grant.intersection_id,
            sim_time=sim_time,
            wait_time=wait,
            trajectory_length=len(grant.reserved_tiles),
        ))

    def notify_deny(self, deny: ReservationDeny, sim_time: float) -> None:
        self.denials.append(DenyEvent(
            vehicle_id=deny.vehicle_id,
            intersection_id=deny.intersection_id,
            sim_time=sim_time,
            reason=deny.reason.name,
        ))

    def notify_cancel(self, cancel: ReservationCancel) -> None:
        self.cancellations.append(cancel)

    def notify_collisions(self, count: int) -> None:
        """
        Record how many vehicles are colliding on this step.

        The simulator reports a gauge — how many are in collision right now —
        not an event count. Summing it counted one collision once per step it
        persisted, so a single crash that took half a second to resolve was
        reported as ten. The peak is the honest reading from a gauge: the most
        vehicles ever in collision at one moment.
        """
        self.collisions = max(self.collisions, count)

    def notify_throughput(self, intersection_id: str, sim_time: float, vpm: float) -> None:
        self.throughput_snapshots.append(ThroughputSnapshot(
            sim_time=sim_time,
            intersection_id=intersection_id,
            vehicles_per_minute=vpm,
        ))

    def reset(self) -> None:
        self.grants.clear()
        self.denials.clear()
        self.cancellations.clear()
        self.throughput_snapshots.clear()
        self.collisions = 0
        self._first_request_times.clear()
