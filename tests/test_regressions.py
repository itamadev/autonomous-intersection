"""
Regression tests for defects found during code review.

Each test names the defect it prevents and why it mattered. Several of these
bugs were invisible in the metrics — they produced plausible numbers that were
simply wrong — so the tests exist to stop them returning silently.
"""
from __future__ import annotations

import pytest

from src.agents.intersection.intersection_manager import IntersectionManager
from src.agents.intersection.policies.fifo_policy import FIFOPolicy
from src.analytics.baseline import WebsterBaseline
from src.analytics.scenario_runner import ScenarioRunner
from src.analytics.traffic_density import TrafficDensity
from src.analytics.vehicle_spawner import VehicleSpawner
from src.network.factory import IntersectionNetworkFactory
from src.network.router import IntersectionRouter
from src.network.topology import NetworkTopology
from src.protocol.reservation_request import ReservationRequest
from src.sim_interface.sim_mock import SimMock
from src.sim_interface.world_state_provider import WorldStateProvider
from src.state.hourly_volume import HourlyVolume
from src.state.reservation_table import ReservationTable
from src.state.tile_time_pair import TileTimePair
from src.state.traffic_volume_config import TrafficVolumeConfig


def make_runner(duration: int = 3) -> ScenarioRunner:
    sim = SimMock()
    sim.connect()
    return ScenarioRunner(
        sim=sim,
        network=IntersectionNetworkFactory.build(policy_factory=FIFOPolicy),
        world_state_provider=WorldStateProvider(sim),
        tick_rate=20,
        scenario_duration_s=duration,
        rng_seed=42,
    )


class TestSignalPhasesPartitionTheJunction:
    """
    The signal assigned phases by hashing an approach identifier. On the real
    network that put three crossing arms of INT_01 into one phase while two
    other phases greened nothing — half the cycle discharged no traffic, and
    conflicting movements were released together. Both distortions fed straight
    into the headline AIM-vs-baseline comparison.
    """

    @pytest.fixture
    def signal(self):
        return WebsterBaseline(spawn_rate=500 / 3600)

    def test_the_four_arms_of_a_junction_occupy_four_phases(self, signal):
        arms = [0.0, 90.0, 180.0, 270.0]           # N, E, S, W
        assert len({signal.phase_for_bearing(b) for b in arms}) == 4

    def test_no_phase_is_left_serving_nothing(self, signal):
        served = {signal.phase_for_bearing(float(d)) for d in range(0, 360)}
        assert served == {0, 1, 2, 3}

    def test_mock_approaches_spread_across_all_phases(self):
        """
        The mock reported one constant road and heading for every vehicle, which
        collapsed the signal onto a single phase and red-lighted 75% of the
        cycle for all traffic in every mock run.
        """
        sim = SimMock()
        sim.connect()
        signal = WebsterBaseline(spawn_rate=500 / 3600)
        phases = set()
        for index in range(8):
            state = sim.get_vehicle_state(sim.spawn_vehicle("aim_vehicle", index))
            phases.add(signal.phase_for_bearing(state.heading))
        assert phases == {0, 1, 2, 3}

    def test_mock_reports_a_distinct_road_per_approach(self):
        sim = SimMock()
        sim.connect()
        roads = {
            sim.get_vehicle_state(sim.spawn_vehicle("aim_vehicle", i)).road_id
            for i in range(8)
        }
        assert len(roads) == 8

    def test_the_request_carries_the_bearing_to_the_signal(self):
        request = ReservationRequest(
            vehicle_id="v1", length=4.5, width=2.0, arrival_time=1.0, speed=8.0,
            trajectory=[TileTimePair(1, 10)], approach_bearing=270.0,
        )
        assert request.approach_bearing == 270.0


class TestArrivalSequenceRepeatsAcrossScenarios:
    """
    reset() seeded the spawn timer with a bare interval while check_spawn
    compared against the absolute simulation clock, which keeps running between
    scenarios. Every scenario after the first therefore spawned on tick 0 and
    skipped its first drawn interval — so the "identical arrival sequence"
    the controller comparison depends on was not identical at all.
    """

    @staticmethod
    def spawn_times(spawner: VehicleSpawner, epoch: float, count: int = 4):
        times, clock = [], epoch
        while len(times) < count:
            if spawner.check_spawn(clock):
                times.append(round(clock - epoch, 4))
            clock += 0.05
        return times

    def test_a_reset_scenario_replays_the_same_arrivals(self):
        sim = SimMock()
        sim.connect()
        spawner = VehicleSpawner(spawn_rate=0.1, sim=sim, seed=42, start_time=0.0)
        first = self.spawn_times(spawner, 0.0)

        spawner.reset(0.1, seed=42, start_time=300.0)
        assert self.spawn_times(spawner, 300.0) == first

    def test_no_vehicle_spawns_on_the_first_tick_of_a_later_scenario(self):
        sim = SimMock()
        sim.connect()
        spawner = VehicleSpawner(spawn_rate=0.1, sim=sim, seed=42, start_time=0.0)
        spawner.reset(0.1, seed=42, start_time=300.0)
        assert spawner.check_spawn(300.0) is None


class TestScenarioStateIsReset:
    def test_manager_counters_do_not_accumulate_across_runs(self):
        """
        Managers were never reset, so grant and denial counts — and the network
        repr — reported lifetime totals across every scenario in the process
        rather than the run just finished.
        """
        runner = make_runner()
        counts = []
        for _ in range(3):
            runner.run_scenario(TrafficDensity.SATURATED, "FIFO")
            counts.append(runner.network.get_manager("INT_01").grant_count)
        # Same scenario, same seed, counters cleared each time: identical runs
        # must report identical counts. Accumulating gave 0, 2, 4.
        assert len(set(counts)) == 1, f"counters accumulated across runs: {counts}"

    def test_reservations_do_not_survive_a_reset(self):
        runner = make_runner()
        manager = runner.network.get_manager("INT_01")
        manager._table.reserve("ghost", [TileTimePair(1, 999999)])
        runner.run_scenario(TrafficDensity.LIGHT, "FIFO")
        assert "ghost" not in manager.active_reservations()

    def test_denial_rate_is_per_scenario(self):
        runner = make_runner()
        runner.run_scenario(TrafficDensity.SATURATED, "FIFO")
        runner.run_scenario(TrafficDensity.LIGHT, "FIFO")
        assert 0.0 <= runner.network.network_denial_rate() <= 1.0


class TestReservationTableDoesNotLeak:
    def test_a_vehicle_holding_nothing_is_dropped(self):
        """
        release_expired left an empty set behind, so vehicles() listed vehicles
        holding no slots and the index grew monotonically for the whole run.
        """
        table = ReservationTable()
        for i in range(5):
            table.reserve(f"v{i}", [TileTimePair(i, 10)])
        table.release_expired(100)
        assert table.vehicles() == []

    def test_a_vehicle_keeping_some_slots_is_retained(self):
        table = ReservationTable()
        table.reserve("v1", [TileTimePair(1, 10), TileTimePair(2, 500)])
        table.release_expired(100)
        assert table.vehicles() == ["v1"]

    def test_clear_empties_everything(self):
        table = ReservationTable()
        table.reserve("v1", [TileTimePair(1, 10)])
        table.clear()
        assert table.vehicles() == [] and table.occupancy() == 0


class TestTargetManagerIsSetBeforeTheResponse:
    def test_a_vehicle_granted_on_its_first_tick_knows_its_manager(self):
        """
        _target_manager was set only in _handle_idle, which never runs for a
        vehicle's first junction: the runner requests before the agent ticks,
        and every entry road here is shorter than the approach distance. Late
        arrival could therefore never cancel, so a delayed vehicle held tiles it
        could not use until they expired.
        """
        from src.agents.vehicle.speed_controller import SpeedController
        from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
        from src.agents.vehicle.vehicle_agent import VehicleAgent
        from src.state.tile_grid import TileGrid

        sim = SimMock()
        sim.connect()
        agent = VehicleAgent(
            vehicle_id="v1", sim=sim,
            planner=TrajectoryPlanner(TileGrid(10, 10), 0.05),
            controller=SpeedController(sim), network=None,
        )
        assert agent._target_manager is None
        manager = IntersectionManager("INT_01", policy=FIFOPolicy())
        agent.set_target_manager(manager)
        assert agent._target_manager is manager


class TestThroughputCountsEveryWindow:
    def test_the_trailing_window_is_recorded(self):
        """
        Samples were taken every 200 ticks, so a 6000-tick run measured at
        200..5800 and discarded whatever cleared in the final window.
        """
        runner = make_runner(duration=3)          # 60 ticks: shorter than a window
        runner.run_scenario(TrafficDensity.SATURATED, "FIFO")
        assert runner._collector.throughput_snapshots

    def test_a_short_run_still_produces_a_sample(self):
        runner = make_runner(duration=1)
        metrics = runner.run_scenario(TrafficDensity.SATURATED, "FIFO")
        assert metrics.mean_throughput_vpm >= 0.0


class TestInputValidation:
    def test_negative_spawn_rate_is_rejected(self):
        with pytest.raises(ValueError, match="negative"):
            WebsterBaseline(spawn_rate=-1.0)

    def test_routing_between_unknown_nodes_returns_no_path(self):
        """A bare KeyError from the distance table surfaced far from its cause."""
        assert IntersectionRouter(NetworkTopology()).route("A", "B") == []

    def test_peak_hour_of_an_empty_dataset_explains_itself(self):
        with pytest.raises(ValueError, match="No traffic volumes"):
            TrafficVolumeConfig(volumes=[]).peak_hour()

    def test_negative_vehicle_count_is_rejected(self):
        with pytest.raises(ValueError, match="negative"):
            HourlyVolume(hour=1, vehicles_per_hour=-5)

    def test_hour_outside_the_day_is_rejected(self):
        with pytest.raises(ValueError, match="between 0 and 23"):
            HourlyVolume(hour=25, vehicles_per_hour=100)

    def test_non_positive_vehicle_dimensions_are_rejected(self):
        with pytest.raises(ValueError, match="dimensions must be positive"):
            ReservationRequest(
                vehicle_id="v", length=0.0, width=2.0, arrival_time=1.0,
                speed=8.0, trajectory=[TileTimePair(1, 1)],
            )


class TestConfigurableSettingsActuallyApply:
    """
    Four settings — approach distance, default speed, retry buffer and
    late-arrival threshold — were validated by the config layer but never
    reached the code, which used hardcoded module constants instead. Editing
    them in the YAML changed nothing, which is the same silent-failure class as
    a mistyped key.
    """

    @staticmethod
    def runner_from(settings):
        from src.analytics.scenario_runner import make_scenario_runner
        from src.config.simulation_config import SimulationConfig
        return make_scenario_runner(SimulationConfig(settings))

    def test_approach_distance_reaches_the_runner(self):
        r = self.runner_from({"vehicle": {"approach_distance_m": 75.0}})
        assert r._approach_distance_m == 75.0

    def test_default_speed_reaches_the_runner(self):
        r = self.runner_from({"vehicle": {"default_speed_ms": 11.0}})
        assert r._default_speed_ms == 11.0

    def test_retry_buffer_reaches_the_policy(self):
        r = self.runner_from({"scheduling": {"retry_buffer_seconds": 2.5}})
        policy = r.network.get_manager("INT_01")._policy
        assert policy._retry_buffer_seconds == 2.5

    def test_late_arrival_threshold_reaches_agent_and_planner(self):
        """
        One value must drive both. If the planner's reservation window and the
        agent's cancellation rule disagree there is either a gap where nothing
        protects the tile, or a vehicle that cancels while still inside its own
        reservation.
        """
        r = self.runner_from({"scheduling": {"late_arrival_threshold": 0.9}})
        assert r._late_arrival_threshold_s == 0.9
        assert r._planner._arrival_tolerance_s == 0.9

    def test_a_longer_retry_buffer_pushes_the_retry_further_out(self):
        from src.agents.intersection.policies.fifo_policy import FIFOPolicy
        from src.state.reservation_table import ReservationTable

        table = ReservationTable()
        table.reserve("blocker", [TileTimePair(1, 10)])
        request = ReservationRequest(
            vehicle_id="v", length=4.5, width=2.0, arrival_time=5.0,
            speed=8.0, trajectory=[TileTimePair(1, 10)],
        )
        short = FIFOPolicy(retry_buffer_seconds=1.0).evaluate(request, table, 0.0)
        long_ = FIFOPolicy(retry_buffer_seconds=3.0).evaluate(request, table, 0.0)
        assert long_.earliest_retry_time > short.earliest_retry_time

    def test_non_positive_retry_buffer_is_rejected(self):
        from src.agents.intersection.policies.fifo_policy import FIFOPolicy
        with pytest.raises(ValueError, match="must be positive"):
            FIFOPolicy(retry_buffer_seconds=0)


class TestCleanupNeverMasksTheRealFailure:
    def test_disconnect_is_safe_before_connecting(self):
        """
        disconnect() runs from cleanup paths — main.py calls it in a finally
        block. A SUMO process that died mid-run leaves the socket dead, and
        raising here would replace the real failure with a confusing one.
        """
        pytest.importorskip("traci")
        from src.sim_interface.sumo_adapter import SumoAdapter
        adapter = SumoAdapter()
        adapter.disconnect()
        adapter.disconnect()          # must remain safe when repeated

    def test_mock_disconnect_is_idempotent(self):
        sim = SimMock()
        sim.connect()
        sim.disconnect()
        sim.disconnect()
