from __future__ import annotations
import csv
from pathlib import Path
from typing import List
from .metrics_aggregator import ScenarioMetrics


_SCENARIO_ORDER = ("Light", "Moderate", "Heavy", "Saturated")

_FIELDNAMES = [
    "scenario_name", "policy_name",
    "total_grants", "total_denials", "denial_rate",
    "mean_wait_time_s", "p95_wait_time_s",
    "mean_throughput_vpm", "total_cancellations", "total_collisions",
]


class ResultsExporter:
    """
    Accumulates ScenarioMetrics from multiple policy runs and exports them.

    Handles combined AIM + baseline exports with side-by-side comparison.
    Uses stdlib csv only — no pandas dependency.

    Usage:
        exporter = ResultsExporter()
        exporter.add_results(aim_results)
        exporter.add_results(baseline_results)
        exporter.export_csv("results/comparison.csv")
        exporter.print_comparison()
    """

    def __init__(self) -> None:
        self._all_results: List[ScenarioMetrics] = []

    def add_results(self, results: List[ScenarioMetrics]) -> None:
        """Append a list of ScenarioMetrics to the accumulated result set."""
        self._all_results.extend(results)

    def export_csv(self, path: str) -> None:
        """
        Write all accumulated results to a CSV file.

        Creates parent directories if they do not exist.
        Overwrites any existing file at the given path.
        """
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=_FIELDNAMES)
            writer.writeheader()
            for m in self._all_results:
                writer.writerow({
                    "scenario_name": m.scenario_name,
                    "policy_name": m.policy_name,
                    "total_grants": m.total_grants,
                    "total_denials": m.total_denials,
                    "denial_rate": round(m.denial_rate, 4),
                    "mean_wait_time_s": round(m.mean_wait_time, 4),
                    "p95_wait_time_s": round(m.p95_wait_time, 4),
                    "mean_throughput_vpm": round(m.mean_throughput_vpm, 4),
                    "total_cancellations": m.total_cancellations,
                    "total_collisions": m.total_collisions,
                })

    def print_comparison(self) -> None:
        """
        Print a formatted comparison table to stdout.

        Groups results by scenario_name, prints all policies side by side
        in Light → Moderate → Heavy → Saturated order.
        """
        by_scenario: dict = {}
        for m in self._all_results:
            by_scenario.setdefault(m.scenario_name, []).append(m)

        col = f"{'Scenario':<12} {'Policy':<12} {'Grants':>8} {'Denials':>8} "
        col += f"{'Deny%':>7} {'MeanWait':>10} {'P95Wait':>10} {'VPM':>8}"
        print(col)
        print("-" * len(col))

        for scenario_name in _SCENARIO_ORDER:
            for m in by_scenario.get(scenario_name, []):
                print(
                    f"{m.scenario_name:<12} {m.policy_name:<12} "
                    f"{m.total_grants:>8} {m.total_denials:>8} "
                    f"{m.denial_rate:>7.1%} {m.mean_wait_time:>10.2f}s "
                    f"{m.p95_wait_time:>10.2f}s {m.mean_throughput_vpm:>8.1f}"
                )
