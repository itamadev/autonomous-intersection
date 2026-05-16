from __future__ import annotations
from dataclasses import dataclass, field
from typing import List
from ..protocol import ReservationGrant, ReservationDeny, ReservationCancel


@dataclass
class GrantEvent:
    vehicle_id: str
    intersection_id: str
    sim_time: float
    wait_time: float        # seconds from first request to grant
    trajectory_length: int  # number of tiles reserved


@dataclass
class DenyEvent:
    vehicle_id: str
    intersection_id: str
    sim_time: float
    reason: str


@dataclass
class ThroughputSnapshot:
    sim_time: float
    intersection_id: str
    vehicles_per_minute: float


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
        self._request_times: dict[str, float] = {}  # request_id → sim_time of request

    def notify_request(self, request_id: str, sim_time: float) -> None:
        """Call when a ReservationRequest is sent."""
        self._request_times[request_id] = sim_time

    def notify_grant(self, grant: ReservationGrant, sim_time: float) -> None:
        wait = sim_time - self._request_times.get(grant.request_id, sim_time)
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
        self._request_times.clear()
