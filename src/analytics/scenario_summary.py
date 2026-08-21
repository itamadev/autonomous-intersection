"""KPIs for one scenario across repeated runs, as mean and spread."""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class ScenarioSummary:
    """
    One scenario's KPIs across repeated runs, as mean and spread.

    Separate from ScenarioMetrics rather than an extension of it, because the two
    answer different questions: ScenarioMetrics is what happened in one run,
    ScenarioSummary is what the scenario does. Conflating them would let a single
    run be reported as though its spread were known.
    """
    scenario_name: str
    policy_name: str
    repeats: int
    mean_wait_time: float
    std_wait_time: float
    mean_p95_wait_time: float
    std_p95_wait_time: float
    mean_throughput_vpm: float
    std_throughput_vpm: float
    mean_denial_rate: float
    std_denial_rate: float
    mean_grants: float
    total_collisions: int

    def __str__(self) -> str:
        return (
            f"[{self.scenario_name} | {self.policy_name}]  (n={self.repeats})\n"
            f"  Wait time — mean: {self.mean_wait_time:.2f} ± {self.std_wait_time:.2f}s  "
            f"P95: {self.mean_p95_wait_time:.2f} ± {self.std_p95_wait_time:.2f}s\n"
            f"  Throughput: {self.mean_throughput_vpm:.1f} ± {self.std_throughput_vpm:.1f} veh/min\n"
            f"  Denial rate: {self.mean_denial_rate:.1%} ± {self.std_denial_rate:.1%}\n"
            f"  Collisions: {self.total_collisions}"
        )
