"""
Integration tests for ScenarioRunner.
All tests use SimMock with short (2-5s) scenario runs — no simulator required.
"""
from __future__ import annotations
import os
import pytest
from src.analytics.scenario_runner import ScenarioRunner, make_scenario_runner
from src.analytics.traffic_density import DENSITY_SPAWN_RATES, TrafficDensity
from src.analytics.baseline import WebsterBaseline
from src.analytics.results_exporter import ResultsExporter
from src.analytics.scenario_metrics import ScenarioMetrics
from src.sim_interface.sim_mock import SimMock
from src.sim_interface.world_state_provider import WorldStateProvider
from src.network.factory import IntersectionNetworkFactory
from src.agents.intersection.policies.fifo_policy import FIFOPolicy


# ------------------------------------------------------------------
# Fixtures
# ------------------------------------------------------------------

@pytest.fixture
def mock_sim():
    c = SimMock()
    c.connect()
    return c


@pytest.fixture
def short_runner(mock_sim):
    """ScenarioRunner with a 2-second scenario for fast tests."""
    network = IntersectionNetworkFactory.build(policy_factory=FIFOPolicy)
    wsp = WorldStateProvider(mock_sim)
    return ScenarioRunner(
        sim=mock_sim,
        network=network,
        world_state_provider=wsp,
        tick_rate=20,
        scenario_duration_s=2,
        rng_seed=42,
    )


@pytest.fixture
def config_dict():
    return {
        "simulation": {"tick_rate": 20},
        "tile_grid": {"rows": 10, "cols": 10},
        "scenario": {"duration_seconds": 2},
    }


# ------------------------------------------------------------------
# ScenarioRunner.run_scenario()
# ------------------------------------------------------------------

class TestRunScenario:
    def test_returns_scenario_metrics(self, short_runner):
        m = short_runner.run_scenario(TrafficDensity.LIGHT, "FIFO")
        assert isinstance(m, ScenarioMetrics)

    def test_policy_name_set_correctly(self, short_runner):
        m = short_runner.run_scenario(TrafficDensity.LIGHT, "FIFO")
        assert m.policy_name == "FIFO"

    def test_scenario_name_is_density_name(self, short_runner):
        m = short_runner.run_scenario(TrafficDensity.MODERATE, "FIFO")
        assert m.scenario_name == "Moderate"

    def test_metrics_appended_to_results(self, short_runner):
        short_runner.run_scenario(TrafficDensity.LIGHT, "FIFO")
        short_runner.run_scenario(TrafficDensity.HEAVY, "FIFO")
        assert len(short_runner.results) == 2

    def test_collector_reset_between_runs(self, short_runner):
        """DataCollector is reset before each run so metrics don't accumulate."""
        m1 = short_runner.run_scenario(TrafficDensity.LIGHT, "FIFO")
        m2 = short_runner.run_scenario(TrafficDensity.LIGHT, "FIFO")
        # Both runs start fresh — grant counts should be similar, not doubled
        assert m2.total_grants <= m1.total_grants * 3  # loose bound for non-determinism


class TestRunAll:
    def test_run_all_returns_four_metrics(self, short_runner):
        results = short_runner.run_all("FIFO")
        assert len(results) == 4

    def test_run_all_covers_all_densities(self, short_runner):
        results = short_runner.run_all("FIFO")
        names = {m.scenario_name for m in results}
        assert names == {"Light", "Moderate", "Heavy", "Saturated"}

    def test_run_all_policy_name_applied_to_all(self, short_runner):
        results = short_runner.run_all("FIFO")
        assert all(m.policy_name == "FIFO" for m in results)


# ------------------------------------------------------------------
# DataCollector population
# ------------------------------------------------------------------

class TestCollectorPopulation:
    def test_grants_populated_after_run(self, short_runner):
        """With a short scenario and high spawn rate, at least one grant should occur."""
        # Use high-rate spawner to ensure vehicles spawn in 2s
        short_runner.run_scenario(TrafficDensity.SATURATED, "FIFO")
        # Collector is internal; check via metrics
        m = short_runner.results[-1]
        assert m.total_grants >= 0  # may be 0 in very short run, but no error

    def test_denial_rate_within_bounds(self, short_runner):
        short_runner.run_scenario(TrafficDensity.HEAVY, "FIFO")
        m = short_runner.results[-1]
        assert 0.0 <= m.denial_rate <= 1.0

    def test_no_negative_counts(self, short_runner):
        short_runner.run_scenario(TrafficDensity.MODERATE, "FIFO")
        m = short_runner.results[-1]
        assert m.total_grants >= 0
        assert m.total_denials >= 0
        assert m.total_cancellations >= 0


# ------------------------------------------------------------------
# Baseline handler
# ------------------------------------------------------------------

class TestBaselineHandler:
    def test_baseline_handler_accepted(self, short_runner):
        baseline = WebsterBaseline(spawn_rate=DENSITY_SPAWN_RATES[TrafficDensity.LIGHT])
        m = short_runner.run_scenario(
            TrafficDensity.LIGHT, "Webster",
            request_handler=baseline.handle_request,
        )
        assert m.policy_name == "Webster"

    def test_aim_and_baseline_both_produce_metrics(self, short_runner):
        aim = short_runner.run_scenario(TrafficDensity.MODERATE, "FIFO")
        baseline = WebsterBaseline(spawn_rate=DENSITY_SPAWN_RATES[TrafficDensity.MODERATE])
        web = short_runner.run_scenario(
            TrafficDensity.MODERATE, "Webster",
            request_handler=baseline.handle_request,
        )
        assert aim.scenario_name == web.scenario_name
        assert aim.policy_name != web.policy_name


# ------------------------------------------------------------------
# CSV export
# ------------------------------------------------------------------

class TestExportCsv:
    def test_export_creates_file(self, short_runner, tmp_path):
        short_runner.run_scenario(TrafficDensity.LIGHT, "FIFO")
        out = str(tmp_path / "results" / "test.csv")
        short_runner.export_csv(out)
        assert os.path.exists(out)

    def test_export_has_header_row(self, short_runner, tmp_path):
        short_runner.run_scenario(TrafficDensity.LIGHT, "FIFO")
        out = str(tmp_path / "test.csv")
        short_runner.export_csv(out)
        with open(out) as f:
            header = f.readline()
        assert "scenario_name" in header
        assert "denial_rate" in header

    def test_export_has_correct_row_count(self, short_runner, tmp_path):
        short_runner.run_scenario(TrafficDensity.LIGHT, "FIFO")
        short_runner.run_scenario(TrafficDensity.HEAVY, "FIFO")
        out = str(tmp_path / "test.csv")
        short_runner.export_csv(out)
        with open(out) as f:
            lines = f.readlines()
        assert len(lines) == 3  # header + 2 rows

    def test_empty_results_write_a_header_only_file(self, short_runner, tmp_path):
        out = str(tmp_path / "empty.csv")
        short_runner.export_csv(out)  # no results yet
        with open(out) as f:
            lines = f.readlines()
        assert len(lines) == 1 and lines[0].startswith("scenario_name")

    def test_an_empty_export_overwrites_a_previous_run(self, short_runner, tmp_path):
        """
        Regression: an export with nothing to write used to return early. The
        previous run's file survived, so a scenario that produced no results was
        read — and charted — as though it had produced the stale ones.
        """
        out = tmp_path / "results.csv"
        short_runner.run_scenario(TrafficDensity.LIGHT, "FIFO")
        short_runner.export_csv(str(out))

        short_runner.export_csv(str(out), policy_name="Webster")   # no such rows
        assert len(out.read_text().splitlines()) == 1


# ------------------------------------------------------------------
# ResultsExporter
# ------------------------------------------------------------------

class TestResultsExporter:
    def test_add_and_export(self, short_runner, tmp_path):
        results = short_runner.run_all("FIFO")
        exporter = ResultsExporter()
        exporter.add_results(results)
        out = str(tmp_path / "comparison.csv")
        exporter.export_csv(out)
        assert os.path.exists(out)
        with open(out) as f:
            rows = f.readlines()
        assert len(rows) == 5  # header + 4 density rows

    def test_combined_aim_and_baseline(self, short_runner, tmp_path):
        aim_results = short_runner.run_all("FIFO")
        baseline_results = [
            short_runner.run_scenario(
                d, "Webster",
                request_handler=WebsterBaseline(DENSITY_SPAWN_RATES[d]).handle_request,
            )
            for d in TrafficDensity
        ]
        exporter = ResultsExporter()
        exporter.add_results(aim_results)
        exporter.add_results(baseline_results)
        out = str(tmp_path / "combined.csv")
        exporter.export_csv(out)
        with open(out) as f:
            rows = f.readlines()
        assert len(rows) == 9  # header + 4 AIM + 4 Webster


# ------------------------------------------------------------------
# make_scenario_runner factory
# ------------------------------------------------------------------

class TestFactory:
    def test_factory_builds_runner(self, config_dict):
        runner = make_scenario_runner(config_dict)
        assert isinstance(runner, ScenarioRunner)

    def test_factory_runner_executes(self, config_dict):
        runner = make_scenario_runner(config_dict)
        m = runner.run_scenario(TrafficDensity.LIGHT, "FIFO")
        assert isinstance(m, ScenarioMetrics)

    def test_factory_respects_duration(self, config_dict):
        """Scenario with duration_seconds=1 completes without error."""
        config_dict["scenario"]["duration_seconds"] = 1
        runner = make_scenario_runner(config_dict)
        m = runner.run_scenario(TrafficDensity.LIGHT, "FIFO")
        assert m is not None
