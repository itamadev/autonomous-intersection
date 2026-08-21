from __future__ import annotations
import math
import statistics
from typing import List
from src.analytics.data_collector import DataCollector
from src.analytics.scenario_metrics import ScenarioMetrics
from src.analytics.scenario_summary import ScenarioSummary






class MetricsAggregator:
    """
    Computes summary statistics from a DataCollector after a scenario run.

    aggregate() reduces one run's events to ScenarioMetrics; summarise() reduces
    several runs of the same scenario to a ScenarioSummary with its spread.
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

    def summarise(
        self,
        runs: List[ScenarioMetrics],
        scenario_name: str,
        policy_name: str,
    ) -> ScenarioSummary:
        """
        Collapse repeated runs of one scenario into a mean and a spread.

        A single run is one sample of a stochastic process — arrivals are drawn
        from a Poisson process, so two runs of the same scenario differ. Reporting
        one run as though it were the result overstates precision; the spread is
        what says whether a gap between two controllers is real.
        """
        if not runs:
            raise ValueError("Cannot summarise an empty list of runs.")

        return ScenarioSummary(
            scenario_name=scenario_name,
            policy_name=policy_name,
            repeats=len(runs),
            mean_wait_time=self._mean(runs, "mean_wait_time"),
            std_wait_time=self._stdev(runs, "mean_wait_time"),
            mean_p95_wait_time=self._mean(runs, "p95_wait_time"),
            std_p95_wait_time=self._stdev(runs, "p95_wait_time"),
            mean_throughput_vpm=self._mean(runs, "mean_throughput_vpm"),
            std_throughput_vpm=self._stdev(runs, "mean_throughput_vpm"),
            mean_denial_rate=self._mean(runs, "denial_rate"),
            std_denial_rate=self._stdev(runs, "denial_rate"),
            mean_grants=self._mean(runs, "total_grants"),
            total_collisions=sum(r.total_collisions for r in runs),
        )

    @staticmethod
    def _mean(runs: List[ScenarioMetrics], field: str) -> float:
        return statistics.mean(getattr(r, field) for r in runs)

    @staticmethod
    def _stdev(runs: List[ScenarioMetrics], field: str) -> float:
        """Sample standard deviation; zero for a single run, which has no spread."""
        if len(runs) < 2:
            return 0.0
        return statistics.stdev(getattr(r, field) for r in runs)

    @staticmethod
    def _percentile(data: List[float], pct: int) -> float:
        """
        Nearest-rank percentile: the smallest value at or above which `pct` of
        the data sits.

        Rank is ceil(n * pct/100), converted to a 0-based index. Truncating
        instead overshoots by one whenever n * pct/100 lands exactly on an
        integer — with 20 samples the "95th percentile" would return the
        maximum, reporting the single worst vehicle as though it were the tail.
        """
        if not data:
            return 0.0
        sorted_data = sorted(data)
        rank = math.ceil(len(sorted_data) * pct / 100.0)
        index = max(0, min(rank - 1, len(sorted_data) - 1))
        return sorted_data[index]
