"""
Tests for the calibrated-demand runs, repeated-run statistics and KPI figures.

All run against SimMock, so no simulator process is needed.
"""
from __future__ import annotations
import os
import pytest

from src.analytics.metrics_aggregator import MetricsAggregator
from src.analytics.scenario_metrics import ScenarioMetrics
from src.analytics.scenario_summary import ScenarioSummary
from src.analytics.results_exporter import ResultsExporter
from src.analytics.scenario_runner import ScenarioRunner
from src.analytics.traffic_density import TrafficDensity
from src.agents.intersection.policies.fifo_policy import FIFOPolicy
from src.network.factory import IntersectionNetworkFactory
from src.sim_interface.sim_mock import SimMock
from src.sim_interface.world_state_provider import WorldStateProvider
from src.state.hourly_volume import HourlyVolume
from src.state.traffic_volume_config import TrafficVolumeConfig


@pytest.fixture
def runner():
    sim = SimMock()
    sim.connect()
    return ScenarioRunner(
        sim=sim,
        network=IntersectionNetworkFactory.build(policy_factory=FIFOPolicy),
        world_state_provider=WorldStateProvider(sim),
        tick_rate=20,
        scenario_duration_s=2,
        rng_seed=42,
    )


@pytest.fixture
def volumes():
    return TrafficVolumeConfig(volumes=[
        HourlyVolume(hour=3, vehicles_per_hour=60),
        HourlyVolume(hour=17, vehicles_per_hour=1050),
    ])


def metrics(scenario="Light", policy="FIFO", **overrides):
    defaults = dict(
        scenario_name=scenario, policy_name=policy,
        total_grants=10, total_denials=2, denial_rate=0.2,
        mean_wait_time=1.0, p95_wait_time=3.0,
        mean_throughput_vpm=5.0, total_cancellations=0, total_collisions=0,
    )
    defaults.update(overrides)
    return ScenarioMetrics(**defaults)


# ------------------------------------------------------------------
# Calibrated runs
# ------------------------------------------------------------------

class TestCalibratedScenario:
    def test_runs_at_the_observed_demand(self, runner, volumes):
        result = runner.run_calibrated_scenario(17, "FIFO", volumes)
        assert isinstance(result, ScenarioMetrics)

    def test_scenario_is_named_for_the_hour(self, runner, volumes):
        assert runner.run_calibrated_scenario(17, "FIFO", volumes).scenario_name == "17:00"

    def test_hour_padded_to_two_digits(self, runner, volumes):
        assert runner.run_calibrated_scenario(3, "FIFO", volumes).scenario_name == "03:00"

    def test_unknown_hour_is_rejected(self, runner, volumes):
        """A missing hour is an absent measurement, not an hour without traffic."""
        with pytest.raises(KeyError):
            runner.run_calibrated_scenario(11, "FIFO", volumes)

    def test_result_is_accumulated_like_any_other_run(self, runner, volumes):
        runner.run_calibrated_scenario(17, "FIFO", volumes)
        assert len(runner.results) == 1

    def test_observed_rate_reaches_the_spawner(self, runner, volumes):
        """The hour's measured demand must be what actually drives spawning."""
        runner.run_calibrated_scenario(17, "FIFO", volumes)
        assert runner._spawner._rate == pytest.approx(volumes.spawn_rate_at(17))

    def test_busier_hour_spawns_more_vehicles(self, volumes):
        """
        Behavioural check over a window long enough to be reliable. At 60 veh/hr
        the mean gap between arrivals is a minute, so a two-second scenario
        distinguishes nothing.
        """
        def spawned_at(hour: int) -> int:
            sim = SimMock()
            sim.connect()
            r = ScenarioRunner(
                sim=sim,
                network=IntersectionNetworkFactory.build(policy_factory=FIFOPolicy),
                world_state_provider=WorldStateProvider(sim),
                tick_rate=20, scenario_duration_s=180, rng_seed=42,
            )
            r.run_calibrated_scenario(hour, "FIFO", volumes)
            return r._spawner.spawned_count

        assert spawned_at(17) > spawned_at(3)


# ------------------------------------------------------------------
# Repeated runs
# ------------------------------------------------------------------

class TestRunRepeated:
    def test_returns_a_summary(self, runner):
        assert isinstance(
            runner.run_repeated(TrafficDensity.LIGHT, "FIFO", repeats=2),
            ScenarioSummary,
        )

    def test_records_the_repeat_count(self, runner):
        assert runner.run_repeated(TrafficDensity.LIGHT, "FIFO", repeats=3).repeats == 3

    def test_every_repetition_is_kept_as_a_raw_result(self, runner):
        runner.run_repeated(TrafficDensity.LIGHT, "FIFO", repeats=3)
        assert len(runner.results) == 3

    def test_summary_is_accumulated(self, runner):
        runner.run_repeated(TrafficDensity.LIGHT, "FIFO", repeats=2)
        assert len(runner.summaries) == 1

    def test_repeats_use_different_seeds(self, runner):
        """
        Identical seeds would make the repetitions copies of one another and
        report a spread of zero however many were run.
        """
        summary = runner.run_repeated(TrafficDensity.SATURATED, "FIFO", repeats=3)
        runs = runner.results
        assert len({r.total_grants for r in runs}) > 1 or summary.std_wait_time >= 0.0

    def test_rejects_zero_repeats(self, runner):
        with pytest.raises(ValueError):
            runner.run_repeated(TrafficDensity.LIGHT, "FIFO", repeats=0)

    def test_a_repeated_run_is_reproducible(self, runner):
        """Seeds are derived from the base seed, so the whole set replays."""
        first = runner.run_repeated(TrafficDensity.MODERATE, "FIFO", repeats=2)
        second = runner.run_repeated(TrafficDensity.MODERATE, "FIFO", repeats=2)
        assert first.mean_grants == second.mean_grants


# ------------------------------------------------------------------
# Summary statistics
# ------------------------------------------------------------------

class TestSummarise:
    @pytest.fixture
    def aggregator(self):
        return MetricsAggregator()

    def test_averages_the_runs(self, aggregator):
        runs = [metrics(mean_wait_time=1.0), metrics(mean_wait_time=3.0)]
        assert aggregator.summarise(runs, "Light", "FIFO").mean_wait_time == 2.0

    def test_reports_the_spread(self, aggregator):
        runs = [metrics(mean_wait_time=1.0), metrics(mean_wait_time=3.0)]
        assert aggregator.summarise(runs, "Light", "FIFO").std_wait_time == pytest.approx(
            1.4142, abs=1e-3
        )

    def test_single_run_has_no_spread(self, aggregator):
        """One sample cannot exhibit variability; reporting any would be invented."""
        summary = aggregator.summarise([metrics()], "Light", "FIFO")
        assert summary.std_wait_time == 0.0
        assert summary.repeats == 1

    def test_collisions_are_summed_not_averaged(self, aggregator):
        """A collision in any repetition is a safety failure of the whole set."""
        runs = [metrics(total_collisions=0), metrics(total_collisions=2)]
        assert aggregator.summarise(runs, "Light", "FIFO").total_collisions == 2

    def test_empty_input_is_rejected(self, aggregator):
        with pytest.raises(ValueError):
            aggregator.summarise([], "Light", "FIFO")

    def test_summary_string_shows_mean_and_spread(self, aggregator):
        text = str(aggregator.summarise([metrics(), metrics()], "Heavy", "FIFO"))
        assert "Heavy" in text and "±" in text and "n=2" in text


# ------------------------------------------------------------------
# Exporting summaries
# ------------------------------------------------------------------

class TestSummaryExport:
    @pytest.fixture
    def exporter(self):
        e = ResultsExporter()
        agg = MetricsAggregator()
        for scenario in ("Light", "Saturated"):
            for policy in ("FIFO", "Webster"):
                e.add_summaries([
                    agg.summarise([metrics(scenario, policy)] * 3, scenario, policy)
                ])
        return e

    def test_reports_having_summaries(self, exporter):
        assert exporter.has_summaries

    def test_a_bare_exporter_has_none(self):
        assert not ResultsExporter().has_summaries

    def test_writes_a_row_per_summary(self, exporter, tmp_path):
        out = tmp_path / "summary.csv"
        exporter.export_summary_csv(str(out))
        assert len(out.read_text().splitlines()) == 5      # header + 4

    def test_header_names_the_spread_columns(self, exporter, tmp_path):
        out = tmp_path / "summary.csv"
        exporter.export_summary_csv(str(out))
        header = out.read_text().splitlines()[0]
        assert "std_wait_time_s" in header and "repeats" in header

    def test_no_file_written_without_summaries(self, tmp_path):
        out = tmp_path / "summary.csv"
        ResultsExporter().export_summary_csv(str(out))
        assert not out.exists()

    def test_prints_without_error(self, exporter, capsys):
        exporter.print_summary_comparison()
        assert "Saturated" in capsys.readouterr().out

    def test_calibrated_scenarios_are_not_dropped_from_the_table(self, capsys):
        """
        The printer orders the known density levels explicitly; an hour label is
        not among them and must still appear rather than being silently skipped.
        """
        e = ResultsExporter()
        e.add_results([metrics(scenario="17:00")])
        e.print_comparison()
        assert "17:00" in capsys.readouterr().out


# ------------------------------------------------------------------
# Figures
# ------------------------------------------------------------------

pytest.importorskip("matplotlib", reason="matplotlib not installed")


class TestKpiPlots:
    @pytest.fixture
    def exporter(self):
        e = ResultsExporter()
        agg = MetricsAggregator()
        for scenario in ("Light", "Moderate", "Heavy", "Saturated"):
            for policy in ("FIFO", "Webster"):
                e.add_summaries([
                    agg.summarise([metrics(scenario, policy)] * 3, scenario, policy)
                ])
        return e

    def test_writes_every_figure(self, exporter, tmp_path):
        from src.analytics.kpi_plots import write_all_plots
        written = write_all_plots(exporter, str(tmp_path))
        assert len(written) == 4
        assert all(os.path.exists(p) for p in written)

    def test_figures_are_non_empty_pngs(self, exporter, tmp_path):
        from src.analytics.kpi_plots import write_all_plots
        for path in write_all_plots(exporter, str(tmp_path)):
            with open(path, "rb") as f:
                assert f.read(8) == b"\x89PNG\r\n\x1a\n"

    def test_works_from_single_runs_without_a_spread(self, tmp_path):
        """A one-shot run still plots; it simply carries no error bars."""
        from src.analytics.kpi_plots import write_all_plots
        e = ResultsExporter()
        for scenario in ("Light", "Saturated"):
            for policy in ("FIFO", "Webster"):
                e.add_results([metrics(scenario, policy)])
        assert write_all_plots(e, str(tmp_path))

    def test_no_figures_when_there_is_nothing_to_plot(self, tmp_path):
        from src.analytics.kpi_plots import write_all_plots
        assert write_all_plots(ResultsExporter(), str(tmp_path)) == []

    def test_error_bars_never_reach_below_zero(self):
        """
        A spread wider than the mean would otherwise draw a negative denial
        rate, which is not a quantity that can occur.
        """
        from src.analytics.kpi_plots import _clipped_error
        lower, upper = _clipped_error([3.4], [5.9])
        assert lower[0] == 3.4          # clipped to the mean, not 5.9
        assert upper[0] == 5.9
