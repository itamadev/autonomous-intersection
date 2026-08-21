"""KPIs for a single scenario run."""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class ScenarioMetrics:
    scenario_name: str
    policy_name: str
    total_grants: int
    total_denials: int
    denial_rate: float
    mean_wait_time: float
    p95_wait_time: float
    mean_throughput_vpm: float
    total_cancellations: int
    total_collisions: int = 0

    def __str__(self) -> str:
        return (
            f"[{self.scenario_name} | {self.policy_name}]\n"
            f"  Grants: {self.total_grants}  Denials: {self.total_denials}  "
            f"Denial rate: {self.denial_rate:.1%}\n"
            f"  Wait time — mean: {self.mean_wait_time:.2f}s  P95: {self.p95_wait_time:.2f}s\n"
            f"  Throughput: {self.mean_throughput_vpm:.1f} veh/min\n"
            f"  Cancellations: {self.total_cancellations}\n"
            f"  Collisions: {self.total_collisions}"
        )
