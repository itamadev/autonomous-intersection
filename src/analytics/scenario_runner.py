from __future__ import annotations
from enum import Enum, auto
from typing import List
from .data_collector import DataCollector
from .metrics_aggregator import MetricsAggregator, ScenarioMetrics


class TrafficDensity(Enum):
    LIGHT      = auto()     # ~200 vehicles/hour
    MODERATE   = auto()     # ~500 vehicles/hour
    HEAVY      = auto()     # ~900 vehicles/hour
    SATURATED  = auto()     # ~1200+ vehicles/hour


class ScenarioRunner:
    """
    Orchestrates experiment runs across traffic density levels.

    For each (density, policy) combination:
      1. Configure VehicleSpawner with the appropriate spawn rate
      2. Run the simulation for SCENARIO_DURATION_S seconds
      3. Collect metrics via DataCollector
      4. Aggregate and store results

    The final results list drives the baseline comparison report.

    TODO: wire up to IntersectionNetwork and CarlaInterface once
    the CARLA environment is configured on Ubuntu/Windows.
    """

    SCENARIO_DURATION_S = 300   # 5 minutes per scenario run
    DENSITY_SPAWN_RATES = {
        TrafficDensity.LIGHT:     200 / 3600,
        TrafficDensity.MODERATE:  500 / 3600,
        TrafficDensity.HEAVY:     900 / 3600,
        TrafficDensity.SATURATED: 1200 / 3600,
    }

    def __init__(self) -> None:
        self._collector = DataCollector()
        self._aggregator = MetricsAggregator()
        self._results: List[ScenarioMetrics] = []

    def run_scenario(self, density: TrafficDensity, policy_name: str) -> ScenarioMetrics:
        """
        Run a single scenario and return its metrics.
        TODO: integrate with live CARLA simulation loop.
        """
        self._collector.reset()
        scenario_name = density.name.capitalize()
        # ... simulation loop goes here ...
        metrics = self._aggregator.aggregate(self._collector, scenario_name, policy_name)
        self._results.append(metrics)
        return metrics

    def run_all(self, policy_name: str) -> List[ScenarioMetrics]:
        """Run all four density levels and return the full results list."""
        return [self.run_scenario(d, policy_name) for d in TrafficDensity]

    def print_summary(self) -> None:
        for m in self._results:
            print(m)
            print()
