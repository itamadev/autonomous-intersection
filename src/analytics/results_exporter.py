from __future__ import annotations
import csv
from pathlib import Path
from typing import Dict, List
from src.analytics.scenario_metrics import ScenarioMetrics
from src.analytics.scenario_summary import ScenarioSummary


# Density levels print in increasing-demand order rather than alphabetically, so
# a trend across the sweep reads down the column. Any scenario not named here —
# a calibrated hour, for instance — follows in the order it was run.
_SCENARIO_ORDER = ("Light", "Moderate", "Heavy", "Saturated")

_FIELDNAMES = [
    "scenario_name", "policy_name",
    "total_grants", "total_denials", "denial_rate",
    "mean_wait_time_s", "p95_wait_time_s",
    "mean_throughput_vpm", "total_cancellations", "total_collisions",
]

_SUMMARY_FIELDNAMES = [
    "scenario_name", "policy_name", "repeats",
    "mean_wait_time_s", "std_wait_time_s",
    "mean_p95_wait_time_s", "std_p95_wait_time_s",
    "mean_throughput_vpm", "std_throughput_vpm",
    "mean_denial_rate", "std_denial_rate",
    "mean_grants", "total_collisions",
]


class ResultsExporter:
    """
    Accumulates results from multiple policy runs and exports them.

    Handles both individual runs (ScenarioMetrics) and repeated-run summaries
    (ScenarioSummary), so a single-run smoke test and a three-repeat experiment
    export through the same path. Uses stdlib csv only — no pandas dependency.

    Usage:
        exporter = ResultsExporter()
        exporter.add_results(aim_results)
        exporter.add_results(baseline_results)
        exporter.export_csv("results/comparison.csv")
        exporter.print_comparison()
    """

    def __init__(self) -> None:
        self._all_results: List[ScenarioMetrics] = []
        self._all_summaries: List[ScenarioSummary] = []

    # ------------------------------------------------------------------
    # Individual runs
    # ------------------------------------------------------------------

    def add_results(self, results: List[ScenarioMetrics]) -> None:
        """Append a list of ScenarioMetrics to the accumulated result set."""
        self._all_results.extend(results)

    def export_csv(self, path: str) -> None:
        """
        Write all accumulated per-run results to a CSV file.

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
        Print a formatted comparison table of individual runs to stdout.

        Groups by scenario, printing all policies side by side.
        """
        by_scenario = self._group(self._all_results)

        col = f"{'Scenario':<12} {'Policy':<12} {'Grants':>8} {'Denials':>8} "
        col += f"{'Deny%':>7} {'MeanWait':>10} {'P95Wait':>10} {'VPM':>8}"
        print(col)
        print("-" * len(col))

        for scenario_name in self._ordered_scenarios(by_scenario):
            for m in by_scenario[scenario_name]:
                print(
                    f"{m.scenario_name:<12} {m.policy_name:<12} "
                    f"{m.total_grants:>8} {m.total_denials:>8} "
                    f"{m.denial_rate:>7.1%} {m.mean_wait_time:>10.2f}s "
                    f"{m.p95_wait_time:>10.2f}s {m.mean_throughput_vpm:>8.1f}"
                )

    # ------------------------------------------------------------------
    # Repeated-run summaries
    # ------------------------------------------------------------------

    def add_summaries(self, summaries: List[ScenarioSummary]) -> None:
        """Append repeated-run summaries to the accumulated set."""
        self._all_summaries.extend(summaries)

    @property
    def has_summaries(self) -> bool:
        """True when repeated runs were performed and a spread is available."""
        return bool(self._all_summaries)

    @property
    def summaries(self) -> List[ScenarioSummary]:
        """Read-only view of the accumulated summaries."""
        return list(self._all_summaries)

    @property
    def results(self) -> List[ScenarioMetrics]:
        """Read-only view of the accumulated per-run results."""
        return list(self._all_results)

    def export_summary_csv(self, path: str) -> None:
        """Write mean and spread per scenario to a CSV file."""
        if not self._all_summaries:
            return
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=_SUMMARY_FIELDNAMES)
            writer.writeheader()
            for s in self._all_summaries:
                writer.writerow({
                    "scenario_name": s.scenario_name,
                    "policy_name": s.policy_name,
                    "repeats": s.repeats,
                    "mean_wait_time_s": round(s.mean_wait_time, 4),
                    "std_wait_time_s": round(s.std_wait_time, 4),
                    "mean_p95_wait_time_s": round(s.mean_p95_wait_time, 4),
                    "std_p95_wait_time_s": round(s.std_p95_wait_time, 4),
                    "mean_throughput_vpm": round(s.mean_throughput_vpm, 4),
                    "std_throughput_vpm": round(s.std_throughput_vpm, 4),
                    "mean_denial_rate": round(s.mean_denial_rate, 4),
                    "std_denial_rate": round(s.std_denial_rate, 4),
                    "mean_grants": round(s.mean_grants, 2),
                    "total_collisions": s.total_collisions,
                })

    def print_summary_comparison(self) -> None:
        """
        Print mean ± spread per scenario to stdout.

        Reporting the spread alongside the mean is what lets a reader judge
        whether a gap between two controllers is a real effect or run-to-run noise.
        """
        by_scenario = self._group(self._all_summaries)

        col = f"{'Scenario':<12} {'Policy':<10} {'n':>3} "
        col += f"{'MeanWait':>16} {'P95Wait':>16} {'VPM':>14} {'Deny%':>14} {'Coll':>5}"
        print(col)
        print("-" * len(col))

        for scenario_name in self._ordered_scenarios(by_scenario):
            for s in by_scenario[scenario_name]:
                print(
                    f"{s.scenario_name:<12} {s.policy_name:<10} {s.repeats:>3} "
                    f"{s.mean_wait_time:>8.2f} ±{s.std_wait_time:>6.2f} "
                    f"{s.mean_p95_wait_time:>8.2f} ±{s.std_p95_wait_time:>6.2f} "
                    f"{s.mean_throughput_vpm:>7.1f} ±{s.std_throughput_vpm:>5.1f} "
                    f"{s.mean_denial_rate:>7.1%} ±{s.std_denial_rate:>5.1%} "
                    f"{s.total_collisions:>5}"
                )

    # ------------------------------------------------------------------
    # Internal
    # ------------------------------------------------------------------

    @staticmethod
    def _group(items: List) -> Dict[str, List]:
        grouped: Dict[str, List] = {}
        for item in items:
            grouped.setdefault(item.scenario_name, []).append(item)
        return grouped

    @staticmethod
    def _ordered_scenarios(grouped: Dict[str, List]) -> List[str]:
        """Known density levels first, in demand order; anything else after."""
        known = [name for name in _SCENARIO_ORDER if name in grouped]
        extra = [name for name in grouped if name not in _SCENARIO_ORDER]
        return known + extra
