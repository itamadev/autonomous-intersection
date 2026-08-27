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
from src.agents.intersection.policies.priority_policy import PriorityPolicy
from src.agents.vehicle.speed_controller import SpeedController
from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
from src.agents.vehicle.vehicle_agent import VehicleAgent
from src.analytics.baseline import WebsterBaseline
from src.analytics.mock_driver import MockDriver
from src.analytics.scenario_runner import ScenarioRunner, make_scenario_runner
from src.analytics.traffic_density import TrafficDensity
from src.analytics.vehicle_spawner import VehicleSpawner
from main import build_parser, validate_arguments
from src.config.config_error import ConfigError
from src.config.simulation_config import SimulationConfig
from src.network.factory import IntersectionNetworkFactory
from src.network.router import IntersectionRouter
from src.network.topology import NetworkTopology
from src.protocol.reservation_deny import ReservationDeny
from src.protocol.reservation_grant import ReservationGrant
from src.protocol.reservation_request import ReservationRequest
from src.protocol.vehicle_priority import VehiclePriority
from src.sim_interface.sim_mock import SimMock
from src.sim_interface.world_state_provider import WorldStateProvider
from src.state.hourly_volume import HourlyVolume
from src.state.reservation_status import ReservationStatus
from src.state.reservation_table import ReservationTable
from src.state.tile_grid import TileGrid
from src.state.tile_time_pair import TileTimePair
from src.state.traffic_volume_config import TrafficVolumeConfig
from src.state.vehicle_state import VehicleState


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


class TestPreemptionNeverStrandsACrossingVehicle:
    """
    Pre-emption used to reset any vehicle not physically inside the junction,
    including one that had just driven out of it. Clearance is only detected
    from the CLEARING state, so such a vehicle never reported clearing: its
    tiles stayed reserved, its route stayed pointed at the junction it had
    already crossed, and it braked to a permanent stop at the next one — a
    stalled car blocking a lane for the rest of the run.
    """

    @staticmethod
    def _agent_mid_crossing():
        sim = SimMock()
        sim.connect()
        network = IntersectionNetworkFactory.build(policy_factory=PriorityPolicy)
        network.register_vehicle_route("car", -50.0, 0.0, 150.0, 0.0)
        agent = VehicleAgent(
            "car", sim,
            TrajectoryPlanner(TileGrid(10, 10), 0.05),
            SpeedController(sim),
            network=network,
        )
        agent.set_target_manager(network.get_manager("INT_01"))
        state = VehicleState(
            "car", 0.0, 0.0, 0.0,
            speed=10.0, heading=90.0,
            reservation_status=ReservationStatus.CLEARING,
            road_id=":INT_01_13_0",           # inside the junction
        )
        agent.tick(state, 10.0)
        return agent, state, network

    def test_a_vehicle_inside_the_junction_is_left_alone(self):
        agent, state, _ = self._agent_mid_crossing()
        agent.on_preempted(state)
        assert state.reservation_status is ReservationStatus.CLEARING

    def test_a_vehicle_that_just_left_the_junction_still_clears(self):
        agent, state, network = self._agent_mid_crossing()
        state.road_id = "INT_01_INT_02"       # out of the junction, still CLEARING
        agent.on_preempted(state)

        assert state.reservation_status is ReservationStatus.CLEARING
        agent.tick(state, 10.5)
        assert network.get_route("car").current_index == 1, (
            "the route must advance past the junction the vehicle crossed"
        )

    def test_a_committed_vehicle_keeps_its_reservation(self):
        """
        A vehicle that has entered the junction cannot stop, so its tiles must
        not be handed to anyone — an emergency vehicle included. Granting over
        them would put two vehicles in the same space.
        """
        policy, table = PriorityPolicy(), ReservationTable()
        tiles = [TileTimePair(1, 100)]

        def request(vehicle_id, priority=VehiclePriority.NORMAL):
            return ReservationRequest(
                vehicle_id, 4.5, 2.0, 10.0, 8.0, tiles, priority=priority
            )

        policy.evaluate(request("car"), table, 0.0)
        table.reserve("car", tiles)
        policy.mark_committed("car")

        result = policy.evaluate(
            request("ambulance", VehiclePriority.EMERGENCY), table, 0.0
        )
        assert isinstance(result, ReservationDeny)

    def test_an_uncommitted_vehicle_is_still_displaceable(self):
        """The guard must not disable pre-emption altogether."""
        policy, table = PriorityPolicy(), ReservationTable()
        tiles = [TileTimePair(1, 100)]

        def request(vehicle_id, priority=VehiclePriority.NORMAL):
            return ReservationRequest(
                vehicle_id, 4.5, 2.0, 10.0, 8.0, tiles, priority=priority
            )

        policy.evaluate(request("car"), table, 0.0)
        table.reserve("car", tiles)

        result = policy.evaluate(
            request("ambulance", VehiclePriority.EMERGENCY), table, 0.0
        )
        assert isinstance(result, ReservationGrant)
        assert result.preempted_vehicle_ids == ["car"]


class TestOverridesCannotBeSilentlyDiscarded:
    """
    override() used to ignore any key it did not hard-code. That is the failure
    the loader's unknown-section check exists to prevent: the run uses the file
    value while the caller believes their flag took effect, and the results are
    filed under settings that were never applied.
    """

    def test_an_unrecognised_key_is_rejected(self):
        with pytest.raises(ConfigError, match="cannot override 'duration_seconds'"):
            SimulationConfig.defaults().override(duration_seconds=60)

    def test_the_error_lists_what_can_be_overridden(self):
        with pytest.raises(ConfigError, match="scenario_duration_s"):
            SimulationConfig.defaults().override(nonsense=1)

    def test_every_overridable_key_reaches_its_property(self):
        config = SimulationConfig.defaults().override(
            tick_rate=25,
            scenario_duration_s=60,
            scheduling_policy="priority",
            sumo_gui=True,
            sumo_net_file="other.net.xml",
        )
        assert config.tick_rate == 25
        assert config.scenario_duration_s == 60
        assert config.scheduling_policy == "priority"
        assert config.sumo_gui is True
        assert config.sumo_net_file == "other.net.xml"

    def test_an_override_is_validated_like_a_file_value(self):
        with pytest.raises(ConfigError, match="greater than 0"):
            SimulationConfig.defaults().override(tick_rate=0)


class TestSpawnerResetAppliesEveryArgument:
    """
    reset() declared emergency_share and emergency_blueprint_id and assigned
    neither, so a caller's values were silently discarded and every scenario
    after the first ran with whatever the constructor was given.
    """

    def test_the_emergency_share_is_applied(self):
        spawner = VehicleSpawner(spawn_rate=0.5, sim=SimMock(), seed=1)
        spawner.reset(0.5, seed=1, emergency_share=1.0)
        assert spawner._emergency_share == 1.0

    def test_the_blueprint_is_applied(self):
        spawner = VehicleSpawner(spawn_rate=0.5, sim=SimMock(), seed=1)
        spawner.reset(0.5, seed=1, emergency_blueprint_id="fire_engine")
        assert spawner._emergency_blueprint_id == "fire_engine"

    def test_omitting_them_keeps_the_current_values(self):
        """
        A sweep that never mentions emergency traffic must not switch it off
        between scenarios.
        """
        spawner = VehicleSpawner(
            spawn_rate=0.5, sim=SimMock(), seed=1, emergency_share=0.25
        )
        spawner.reset(0.5, seed=1)
        assert spawner._emergency_share == 0.25

    def test_an_impossible_share_is_rejected(self):
        spawner = VehicleSpawner(spawn_rate=0.5, sim=SimMock(), seed=1)
        with pytest.raises(ValueError, match="between 0 and 1"):
            spawner.reset(0.5, emergency_share=1.5)


class TestTheRunnerAndDriverShareOnePlanner:
    """
    The runner used to build its own TrajectoryPlanner alongside the driver's.
    The planner fixes the tick duration trajectory timesteps are expressed in,
    and the runner derives the timestep it expires reservations at from the same
    figure — so two planners on different time bases would free reservations
    early or late with nothing in the output to show why.
    """

    def test_the_runner_adopts_the_driver_planner(self):
        sim = SimMock()
        sim.connect()
        network = IntersectionNetworkFactory.build(policy_factory=FIFOPolicy)
        grid = TileGrid(10, 10)
        planner = TrajectoryPlanner(grid, 0.1)
        driver = MockDriver(network=network, tile_grid=grid, planner=planner)

        runner = ScenarioRunner(
            sim=sim,
            network=network,
            world_state_provider=WorldStateProvider(sim),
            tile_grid=grid,
            tick_rate=20,               # would have implied 0.05, not 0.1
            driver=driver,
        )
        assert runner._planner is planner
        assert runner._planner.tick_duration == 0.1

    def test_the_default_driver_still_supplies_one(self):
        runner = make_runner()
        assert runner._planner is runner._driver.planner
        assert runner._planner.tick_duration == pytest.approx(0.05)

    def test_the_shipped_wiring_agrees_with_the_config(self):
        config = SimulationConfig.load("config/simulation_config.yaml")
        runner = make_scenario_runner(config, use_sumo=False)
        assert runner._planner is runner._driver.planner
        assert runner._planner.tick_duration == pytest.approx(config.tick_duration)


class TestCommitmentIsRecordedTheTickTheJunctionIsEntered:
    """
    Commitment used to be noted from the CLEARING handler. Both drivers move a
    vehicle to CLEARING in after_agent_tick(), which runs *after* the agent
    ticks — so for one tick a vehicle physically inside the junction was still
    GRANTED and still displaceable.

    In that window an emergency request was granted over its tiles, the manager
    released them, and on_preempted then exempted the crossing vehicle from
    stopping: two vehicles in one space, the exact hazard the commitment rule
    exists to prevent.
    """

    @staticmethod
    def _crossing_agent(status: ReservationStatus):
        sim = SimMock()
        sim.connect()
        network = IntersectionNetworkFactory.build(policy_factory=PriorityPolicy)
        network.register_vehicle_route("car", -50.0, 0.0, 150.0, 0.0)
        manager = network.get_manager("INT_01")
        agent = VehicleAgent(
            "car", sim,
            TrajectoryPlanner(TileGrid(10, 10), 0.05),
            SpeedController(sim),
            network=network,
        )
        agent.set_target_manager(manager)
        state = VehicleState(
            "car", 0.0, 0.0, 0.0,
            speed=10.0, heading=90.0,
            reservation_status=status,
            road_id=":INT_01_13_0",           # physically inside the junction
        )
        return agent, state, manager

    def test_a_granted_vehicle_inside_the_junction_is_committed(self):
        agent, state, manager = self._crossing_agent(ReservationStatus.GRANTED)
        agent.tick(state, 10.0)

        assert state.reservation_status is ReservationStatus.GRANTED, (
            "the driver has not moved it to CLEARING yet — that is the window"
        )
        assert "car" in manager._policy._committed

    def test_an_emergency_cannot_take_its_tiles_in_that_window(self):
        agent, state, manager = self._crossing_agent(ReservationStatus.GRANTED)
        tiles = [TileTimePair(1, 100)]
        manager.handle_request(
            ReservationRequest("car", 4.5, 2.0, 10.0, 8.0, tiles), 0.0
        )
        agent.tick(state, 10.0)

        result = manager.handle_request(
            ReservationRequest(
                "ambulance", 4.5, 2.0, 10.0, 8.0, tiles,
                priority=VehiclePriority.EMERGENCY,
            ),
            0.0,
        )
        assert isinstance(result, ReservationDeny)
        assert manager.active_reservations() == ["car"]

    def test_a_vehicle_still_approaching_is_not_committed(self):
        """The guard must not mark everything committed on sight."""
        agent, state, manager = self._crossing_agent(ReservationStatus.GRANTED)
        state.road_id = "INT_01_INT_02"       # on the approach, not in the junction
        agent.tick(state, 10.0)
        assert "car" not in manager._policy._committed

    def test_commitment_survives_the_move_to_clearing(self):
        agent, state, manager = self._crossing_agent(ReservationStatus.GRANTED)
        agent.tick(state, 10.0)
        state.reservation_status = ReservationStatus.CLEARING   # what the driver does
        agent.tick(state, 10.05)
        assert "car" in manager._policy._committed


class TestARunModeIsRequired:
    """
    Flags like --duration and --gui modify a run; they do not select one. Given
    only those, main() used to load the config, start a SUMO process, print the
    banner — with --gui, open the window — and only then report that there was
    nothing to run. The README documented two such commands, so following it
    produced a window that opened and closed again.
    """

    @staticmethod
    def _args(**overrides):
        parser = build_parser()
        args = parser.parse_args([])
        for key, value in overrides.items():
            setattr(args, key, value)
        return args

    def test_no_run_mode_is_rejected(self):
        with pytest.raises(ConfigError, match="no run mode given"):
            validate_arguments(self._args(duration=60))

    def test_the_message_lists_the_run_modes(self):
        with pytest.raises(ConfigError, match="--peak-hour"):
            validate_arguments(self._args(gui=True))

    def test_the_message_explains_what_the_other_flags_do(self):
        """The confusion is that --duration and --gui look like run modes."""
        with pytest.raises(ConfigError, match="do not select one"):
            validate_arguments(self._args(gui=True, duration=60))

    @pytest.mark.parametrize("mode", [
        {"all": True},
        {"density": "light"},
        {"hour": 8},
        {"peak_hour": True},
    ])
    def test_every_run_mode_is_accepted(self, mode):
        validate_arguments(self._args(**mode))       # must not raise

    def test_hour_zero_counts_as_a_run_mode(self):
        """Midnight is falsy; `if args.hour` would have rejected it."""
        validate_arguments(self._args(hour=0))

    def test_a_run_mode_with_modifiers_is_accepted(self):
        validate_arguments(self._args(density="light", gui=True, duration=60))


class TestMockRunsCanRefuseARequest:
    """
    The mock planner reserved one tick per tile while a vehicle occupies one for
    several, so two vehicles could hold the same tile a tick apart and cross
    together. Conflict detection never fired: a mock run produced no denial at
    any demand, measured up to fifty times the saturated rate.

    Nothing reported depended on it — the study runs on live SUMO, which uses
    plan_from_path and always reserved the full occupancy. But --mock is the
    documented CI path, and a mechanism that cannot fire there is a mechanism CI
    cannot protect.
    """

    @staticmethod
    def _mock_run(rate_multiplier: float):
        sim = SimMock()
        sim.connect()
        base = dict(zip(TrafficDensity, (200 / 3600, 500 / 3600, 900 / 3600, 1200 / 3600)))
        runner = ScenarioRunner(
            sim=sim,
            network=IntersectionNetworkFactory.build(policy_factory=FIFOPolicy),
            world_state_provider=WorldStateProvider(sim),
            tick_rate=20,
            scenario_duration_s=120,
            rng_seed=42,
            density_spawn_rates={d: r * rate_multiplier for d, r in base.items()},
        )
        return runner.run_scenario(TrafficDensity.SATURATED, "FIFO")

    def test_heavy_contention_produces_denials(self, capsys):
        metrics = self._mock_run(20)
        capsys.readouterr()
        assert metrics.total_denials > 0, (
            "the mock refused nobody under 20x saturated demand — conflict "
            "detection is inert, not merely unexercised"
        )

    def test_denials_rise_with_demand(self, capsys):
        light, heavy = self._mock_run(5), self._mock_run(50)
        capsys.readouterr()
        assert heavy.total_denials > light.total_denials

    def test_the_shipped_densities_are_unaffected(self, capsys):
        """
        At the documented rates contention is genuinely low, so this changes
        nothing a user sees — which is why it was invisible.
        """
        metrics = self._mock_run(1)
        capsys.readouterr()
        assert metrics.total_grants > 0


class TestBothPlannersReserveOccupancy:
    """
    plan_from_path (live SUMO) and plan (mock) approximate different things —
    a traced path against a straight line — but both must hold a tile for as
    long as the vehicle is in it. Approximating the geometry is fine;
    approximating the occupancy makes the reservation meaningless.
    """

    @staticmethod
    def _ticks_per_tile(pairs):
        from collections import Counter
        per_tile = Counter(p.tile_id for p in pairs)
        return min(per_tile.values())

    def test_the_mock_planner_holds_a_tile_for_more_than_one_tick(self):
        grid = TileGrid(10, 10, tile_size_m=2.2)
        planner = TrajectoryPlanner(grid, 0.05)
        state = VehicleState("v", 0, 0, 0, speed=8.0, heading=90.0)
        traj = planner.plan(state, 100, grid.tile_id(5, 0), grid.tile_id(5, 9))
        assert self._ticks_per_tile(traj) > 1

    def test_the_live_planner_does_too(self):
        grid = TileGrid(10, 10, tile_size_m=2.2)
        planner = TrajectoryPlanner(grid, 0.05)
        traj = planner.plan_from_path(
            [(-11.0, 0.0), (11.0, 0.0)], 0.0, 0.0, arrival_time=5.0, speed=8.0
        )
        assert self._ticks_per_tile(traj) > 1


class TestCommitmentSurvivesTheDriverMovingTheVehicle:
    """
    The runner records commitment for every vehicle before it judges any
    request. That is not sufficient on its own: the driver moves a granted
    vehicle into the junction from inside the same loop, and agents after it
    have not requested yet. For the rest of that tick the vehicle was inside the
    junction and not committed, so an emergency request took its tiles — and
    on_preempted then exempts it, because it is already crossing.

    Reproduced before the fix at raised demand: vehicles displaced mid-crossing
    with _was_in_junction still False.
    """

    @staticmethod
    def _run(rate_multiplier, seed, watcher):
        sim = SimMock()
        sim.connect()
        base = dict(zip(TrafficDensity, (200 / 3600, 500 / 3600, 900 / 3600, 1200 / 3600)))
        runner = ScenarioRunner(
            sim=sim,
            network=IntersectionNetworkFactory.build(policy_factory=PriorityPolicy),
            world_state_provider=WorldStateProvider(sim),
            tick_rate=20,
            scenario_duration_s=60,
            rng_seed=seed,
            emergency_share=0.3,
            density_spawn_rates={d: r * rate_multiplier for d, r in base.items()},
        )
        original = VehicleAgent.on_preempted

        def watched(self, state):
            watcher(self, state)
            return original(self, state)

        VehicleAgent.on_preempted = watched
        try:
            runner.run_scenario(TrafficDensity.SATURATED, "FIFO")
        finally:
            VehicleAgent.on_preempted = original

    @pytest.mark.parametrize("rate_multiplier", [20, 30])
    def test_nobody_is_displaced_while_crossing(self, rate_multiplier, capsys):
        offences = []

        def watch(agent, state):
            if state.is_in_junction:
                offences.append(agent.vehicle_id)

        self._run(rate_multiplier, 42, watch)
        capsys.readouterr()
        assert offences == [], (
            f"{len(offences)} vehicles were displaced while inside the junction"
        )

    def test_a_vehicle_in_the_junction_is_committed_immediately(self):
        """
        The unit-level guarantee: the moment a driver reports a vehicle inside a
        junction, the manager must already know it cannot yield.
        """
        sim = SimMock()
        sim.connect()
        network = IntersectionNetworkFactory.build(policy_factory=PriorityPolicy)
        network.register_vehicle_route("car", -50.0, 0.0, 150.0, 0.0)
        manager = network.get_manager("INT_01")
        agent = VehicleAgent(
            "car", sim,
            TrajectoryPlanner(TileGrid(10, 10), 0.05),
            SpeedController(sim),
            network=network,
        )
        agent.set_target_manager(manager)
        state = VehicleState(
            "car", 0.0, 0.0, 0.0, speed=10.0, heading=90.0,
            reservation_status=ReservationStatus.GRANTED,
            road_id="INT_01_INT_02",
        )
        agent.note_junction_entry(state)
        assert "car" not in manager._policy._committed

        # What MockDriver.after_agent_tick does at the end of a tick.
        state.road_id = ":INT_01_13_0"
        agent.note_junction_entry(state)
        assert "car" in manager._policy._committed


class TestVehiclesCannotOutrunTheirOwnPlan:
    """
    VehicleAgent guards lateness but not earliness, and that asymmetry is
    deliberate: the confirmed arrival is predicted from the vehicle's own
    kinematics and the granted profile commands exactly that speed, so traffic
    can delay a vehicle but nothing makes it early.

    Adding a symmetric guard that holds a vehicle back was measured and is
    harmful — braking invalidates the prediction the grant came from, so the
    vehicle misses the slot it is waiting for, and throughput at Heavy density
    halved. This test records the property the omission relies on, so that if it
    ever stops holding the omission stops being safe.
    """

    def test_a_granted_vehicle_is_never_far_ahead_of_its_slot(self, capsys):
        sim = SimMock()
        sim.connect()
        runner = ScenarioRunner(
            sim=sim,
            network=IntersectionNetworkFactory.build(policy_factory=FIFOPolicy),
            world_state_provider=WorldStateProvider(sim),
            tick_rate=20, scenario_duration_s=60, rng_seed=42,
        )
        early = []
        original = VehicleAgent.note_junction_entry

        def watched(self, state):
            if (state.is_in_junction and not self._was_in_junction
                    and self._current_grant is not None):
                if state.late_arrival_delta < -self._late_arrival_threshold_s:
                    early.append((self.vehicle_id, state.late_arrival_delta))
            return original(self, state)

        VehicleAgent.note_junction_entry = watched
        try:
            runner.run_scenario(TrafficDensity.HEAVY, "FIFO")
        finally:
            VehicleAgent.note_junction_entry = original
        capsys.readouterr()

        assert early == [], f"vehicles entered ahead of their slot: {early[:5]}"

    def test_the_profile_is_followed_from_the_confirmed_time(self):
        """The first profile entry is the speed the prediction assumed."""
        sim = SimMock()
        sim.connect()
        agent = VehicleAgent(
            "car", sim,
            TrajectoryPlanner(TileGrid(10, 10), 0.05),
            SpeedController(sim),
        )
        agent.on_grant(ReservationGrant(
            vehicle_id="car", request_id="r1", confirmed_arrival_time=10.0,
            speed_profile=[6.0, 7.0], reserved_tiles=[TileTimePair(1, 200)],
        ))
        state = VehicleState("car", 0.0, 0.0, 0.0, speed=6.0, heading=90.0,
                             reservation_status=ReservationStatus.GRANTED,
                             road_id="road_0")
        agent.tick(state, 10.0)
        assert sim.last_speed_command("car") == 6.0
