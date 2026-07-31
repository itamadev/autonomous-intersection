from __future__ import annotations
import statistics
from dataclasses import dataclass
from typing import List
from .data_collector import DataCollector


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


class MetricsAggregator:
    """
    Computes summary statistics from a DataCollector after a scenario run.
    Produces ScenarioMetrics objects that ScenarioRunner collects for comparison.
    """

    def aggregate(
        self,
        collector: DataCollector,
        scenario_name: str,
        policy_name: str,
    ) -> ScenarioMetrics:
        wait_times = [g.wait_time for g in collector.grants]
        throughputs = [s.vehicles_per_minute for s in collector.throughput_snapshots]
        total = len(collector.grants) + len(collector.denials)

        return ScenarioMetrics(
            scenario_name=scenario_name,
            policy_name=policy_name,
            total_grants=len(collector.grants),
            total_denials=len(collector.denials),
            denial_rate=len(collector.denials) / total if total > 0 else 0.0,
            mean_wait_time=statistics.mean(wait_times) if wait_times else 0.0,
            p95_wait_time=self._percentile(wait_times, 95),
            mean_throughput_vpm=statistics.mean(throughputs) if throughputs else 0.0,
            total_cancellations=len(collector.cancellations),
            total_collisions=collector.collisions,
        )

    @staticmethod
    def _percentile(data: List[float], pct: int) -> float:
        if not data:
            return 0.0
        sorted_data = sorted(data)
        index = int(len(sorted_data) * pct / 100)
        return sorted_data[min(index, len(sorted_data) - 1)]
