"""
Regression tests for the second full-repository code review.

Same contract as tests/test_regressions.py: one class per defect, named for the
behaviour it protects, with a docstring saying what went wrong and why the wrong
behaviour was hard to see from the metrics alone.
"""
from __future__ import annotations

import importlib.util

import pytest

from src.agents.intersection.intersection_manager import IntersectionManager
from src.agents.intersection.policies.fifo_policy import FIFOPolicy
from src.agents.intersection.policies.priority_policy import PriorityPolicy
from src.protocol.reservation_deny import ReservationDeny
from src.protocol.reservation_grant import ReservationGrant
from src.protocol.reservation_request import ReservationRequest
from src.protocol.vehicle_priority import VehiclePriority
from src.state.reservation_table import ReservationTable
from src.state.tile_time_pair import TileTimePair


def request_for(
    vehicle_id: str,
    trajectory,
    priority: VehiclePriority = VehiclePriority.NORMAL,
    arrival_time: float = 1.0,
) -> ReservationRequest:
    return ReservationRequest(
        vehicle_id=vehicle_id,
        length=4.5,
        width=2.0,
        arrival_time=arrival_time,
        speed=8.0,
        trajectory=list(trajectory),
        priority=priority,
    )


class TestAVehicleIsNotBlockedByItsOwnReservation:
    """
    reserve() counted the requester's own slots as conflicts, so a vehicle that
    re-planned was refused by itself. PriorityPolicy already excluded the
    requester from its conflict set deliberately, and the table then overruled
    that with a RuntimeError, which the manager converted into a CONFLICT deny
    *and* used as grounds to forget everything it knew about a vehicle that was
    still holding tiles.
    """

    @pytest.fixture
    def table(self) -> ReservationTable:
        return ReservationTable()

    def test_replanning_over_its_own_tiles_is_allowed(self, table):
        trajectory = [TileTimePair(1, 10), TileTimePair(2, 11)]
        table.reserve("v1", trajectory)
        table.reserve("v1", trajectory)
        assert table.vehicles() == ["v1"]
        assert table.occupancy() == 2

    def test_replanning_releases_the_tiles_the_new_plan_abandons(self, table):
        table.reserve("v1", [TileTimePair(1, 10)])
        table.reserve("v1", [TileTimePair(2, 11)])
        assert table.owner(TileTimePair(1, 10)) is None
        assert table.owner(TileTimePair(2, 11)) == "v1"

    def test_a_refused_replan_leaves_the_original_reservation_standing(self, table):
        table.reserve("v1", [TileTimePair(1, 10)])
        table.reserve("v2", [TileTimePair(2, 11)])
        with pytest.raises(RuntimeError):
            table.reserve("v1", [TileTimePair(1, 10), TileTimePair(2, 11)])
        assert table.owner(TileTimePair(1, 10)) == "v1"
        assert table.owner(TileTimePair(2, 11)) == "v2"

    def test_another_vehicle_is_still_refused(self, table):
        table.reserve("v1", [TileTimePair(1, 10)])
        with pytest.raises(RuntimeError):
            table.reserve("v2", [TileTimePair(1, 10)])

    @pytest.mark.parametrize("policy_class", [FIFOPolicy, PriorityPolicy])
    def test_both_policies_grant_a_holder_its_own_trajectory_again(self, policy_class):
        """
        The two policies are documented as substitutable, but only PriorityPolicy
        discarded the requester from its blockers — so on the same input FIFO
        denied where Priority granted, and Priority's grant was then reversed by
        the table anyway.
        """
        manager = IntersectionManager("INT_01", policy_class())
        trajectory = [TileTimePair(1, 10), TileTimePair(2, 11)]

        first = manager.handle_request(request_for("A", trajectory), 0.0)
        second = manager.handle_request(request_for("A", trajectory), 0.05)

        assert isinstance(first, ReservationGrant)
        assert isinstance(second, ReservationGrant)

    def test_a_holder_that_replans_stays_displaceable_by_an_ambulance(self):
        """
        A vehicle that re-requested lost its recorded priority, because the
        manager's race-recovery path called forget() on it while it still held
        its tiles. _priority_of then judged it by the unknown-holder rule —
        EMERGENCY — so an ambulance could never pre-empt it again.
        """
        manager = IntersectionManager("INT_01", PriorityPolicy())
        trajectory = [TileTimePair(1, 10), TileTimePair(2, 11)]

        manager.handle_request(request_for("A", trajectory), 0.0)
        manager.handle_request(request_for("A", trajectory), 0.05)

        ambulance = manager.handle_request(
            request_for("AMB", trajectory, VehiclePriority.EMERGENCY), 0.1
        )
        assert isinstance(ambulance, ReservationGrant)
        assert ambulance.preempted_vehicle_ids == ["A"]

    def test_a_committed_holder_that_replans_is_still_protected(self):
        """A vehicle already in the junction cannot be displaced at any priority."""
        manager = IntersectionManager("INT_01", PriorityPolicy())
        trajectory = [TileTimePair(1, 10), TileTimePair(2, 11)]

        manager.handle_request(request_for("A", trajectory), 0.0)
        manager.mark_committed("A")
        manager.handle_request(request_for("A", trajectory), 0.05)

        ambulance = manager.handle_request(
            request_for("AMB", trajectory, VehiclePriority.EMERGENCY), 0.1
        )
        assert isinstance(ambulance, ReservationDeny)
        assert manager.active_reservations() == ["A"]

    # The race branch itself is covered by TestARefusedRequestNeverStrandsTiles:
    # a refused requester now gives up any earlier reservation, so there is no
    # longer a live holder left behind for a later request to judge.


class TestASignalGrantConfirmsTheArrivalNotTheEndOfGreen:
    """
    WebsterBaseline set confirmed_arrival_time to the moment its green ends, to
    stop a vehicle held up in the queue from cancelling and waiting another
    cycle. But confirmed_arrival_time is read everywhere else as *the earliest
    moment the vehicle may enter*: MockDriver refuses to move a granted vehicle
    while `late_arrival_delta < 0`. Every baseline vehicle was therefore parked
    outside the junction until its own green expired, and the AIM-vs-signal
    delta the whole study reports was measuring that hold as well as Webster's
    timing.

    The two meanings are now separate fields: confirmed_arrival_time is when the
    vehicle may go, valid_until is when the permission lapses.
    """

    @pytest.fixture
    def signal(self):
        from src.analytics.baseline import WebsterBaseline

        return WebsterBaseline(spawn_rate=500 / 3600)

    def green_arrival(self, signal, bearing: float = 0.0) -> float:
        """A moment at which a vehicle on this bearing has a green."""
        phase = signal.phase_for_bearing(bearing)
        return phase * signal.green_duration + signal.green_duration / 2

    def test_a_green_grant_confirms_the_vehicles_own_arrival(self, signal):
        arrival = self.green_arrival(signal)
        grant = signal.handle_request(
            request_for("v1", [TileTimePair(1, 10)], arrival_time=arrival), arrival
        )
        assert isinstance(grant, ReservationGrant)
        assert grant.confirmed_arrival_time == pytest.approx(arrival)

    def test_the_permission_lasts_until_the_green_ends(self, signal):
        arrival = self.green_arrival(signal)
        phase = signal.phase_for_bearing(0.0)
        grant = signal.handle_request(
            request_for("v1", [TileTimePair(1, 10)], arrival_time=arrival), arrival
        )
        assert grant.valid_until == pytest.approx(
            (phase + 1) * signal.green_duration
        )

    def test_an_aim_grant_carries_no_deadline_of_its_own(self):
        """
        FIFO and Priority time a grant to the vehicle's own kinematics, so the
        lateness rule stays where it was: the agent's tolerance around the
        confirmed arrival.
        """
        grant = FIFOPolicy().evaluate(
            request_for("v1", [TileTimePair(1, 10)]), ReservationTable(), 0.0
        )
        assert grant.valid_until is None

    def test_a_baseline_grant_does_not_hold_a_vehicle_past_its_arrival(self):
        """
        The measurable symptom: over a mock run, no granted vehicle was told to
        wait longer than the moment it predicted it would reach the line.
        """
        from src.analytics.baseline import WebsterBaseline
        from src.analytics.scenario_runner import make_scenario_runner
        from src.analytics.traffic_density import TrafficDensity

        runner = make_scenario_runner(None, use_sumo=False)
        signal = WebsterBaseline(runner.spawn_rate_for(TrafficDensity.MODERATE))
        holds = []

        def handler(request, current_time):
            result = signal.handle_request(request, current_time)
            if isinstance(result, ReservationGrant):
                holds.append(result.confirmed_arrival_time - request.arrival_time)
            return result

        runner.run_scenario(
            TrafficDensity.MODERATE, "Webster",
            request_handler=handler, simulator_right_of_way=True,
        )
        runner.disconnect()

        assert holds, "the run produced no grants to check"
        assert max(holds) == pytest.approx(0.0, abs=1e-9), (
            f"granted vehicles were held up to {max(holds):.2f}s past their arrival"
        )


class TestALateVehicleCancelsOnlyWhenItsPermissionHasLapsed:
    """
    _check_late_arrival compared against confirmed_arrival_time plus a fixed
    tolerance, which is right for an AIM grant and wrong for a signal: a queue
    discharges together, so a vehicle a few seconds behind its prediction is
    still entitled to go while its green lasts. It now cancels at the grant's
    own deadline where one is given.
    """

    def agent_with_grant(self, valid_until):
        from src.agents.vehicle.speed_controller import SpeedController
        from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
        from src.agents.vehicle.vehicle_agent import VehicleAgent
        from src.sim_interface.sim_mock import SimMock
        from src.state.reservation_status import ReservationStatus
        from src.state.tile_grid import TileGrid
        from src.state.vehicle_state import VehicleState

        sim = SimMock()
        sim.connect()
        manager = IntersectionManager("INT_01", FIFOPolicy())
        agent = VehicleAgent(
            "car", sim, TrajectoryPlanner(TileGrid(10, 10), 0.05),
            SpeedController(sim), late_arrival_threshold_s=0.5,
        )
        agent.set_target_manager(manager)
        manager.handle_request(
            request_for("car", [TileTimePair(1, 200)], arrival_time=10.0), 0.0
        )
        agent.on_grant(ReservationGrant(
            vehicle_id="car", request_id="r1", confirmed_arrival_time=10.0,
            speed_profile=[8.0], reserved_tiles=[TileTimePair(1, 200)],
            valid_until=valid_until,
        ))
        state = VehicleState("car", 0.0, 0.0, 0.0, speed=8.0, heading=90.0,
                             reservation_status=ReservationStatus.GRANTED,
                             road_id="road_0")
        return agent, state, manager

    def test_a_grant_with_a_deadline_survives_past_the_default_tolerance(self):
        from src.state.reservation_status import ReservationStatus

        agent, state, manager = self.agent_with_grant(valid_until=16.0)
        agent.tick(state, 13.0)
        assert state.reservation_status == ReservationStatus.GRANTED
        assert manager.active_reservations() == ["car"]

    def test_a_grant_with_a_deadline_is_given_up_once_it_lapses(self):
        from src.state.reservation_status import ReservationStatus

        agent, state, manager = self.agent_with_grant(valid_until=16.0)
        agent.tick(state, 16.5)
        assert state.reservation_status == ReservationStatus.IDLE
        assert manager.active_reservations() == []

    def test_a_grant_without_a_deadline_still_uses_the_tolerance(self):
        from src.state.reservation_status import ReservationStatus

        agent, state, manager = self.agent_with_grant(valid_until=None)
        agent.tick(state, 11.0)
        assert state.reservation_status == ReservationStatus.IDLE
        assert manager.active_reservations() == []


class TestCancellingAlwaysReleasesTheTiles:
    """
    send_cancel did nothing at all when _pending_request_id was empty — no
    handle_cancel, no clearing of the grant — yet _check_late_arrival went to
    IDLE regardless. The vehicle then re-requested with its own slots still
    reserved under its id, and (before the reservation-table fix) was refused by
    itself for as long as those slots lasted. The tiles are held against the
    vehicle id, so the release never needed the request id in the first place.
    """

    def agent_holding_tiles(self, request_id):
        from src.agents.vehicle.speed_controller import SpeedController
        from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
        from src.agents.vehicle.vehicle_agent import VehicleAgent
        from src.sim_interface.sim_mock import SimMock
        from src.state.reservation_status import ReservationStatus
        from src.state.tile_grid import TileGrid
        from src.state.vehicle_state import VehicleState

        sim = SimMock()
        sim.connect()
        manager = IntersectionManager("INT_01", FIFOPolicy())
        manager.handle_request(
            request_for("car", [TileTimePair(1, 200)], arrival_time=10.0), 0.0
        )
        agent = VehicleAgent(
            "car", sim, TrajectoryPlanner(TileGrid(10, 10), 0.05),
            SpeedController(sim), late_arrival_threshold_s=0.5,
        )
        agent.set_target_manager(manager)
        agent.on_grant(ReservationGrant(
            vehicle_id="car", request_id=request_id, confirmed_arrival_time=10.0,
            speed_profile=[8.0], reserved_tiles=[TileTimePair(1, 200)],
        ))
        state = VehicleState("car", 0.0, 0.0, 0.0, speed=8.0, heading=90.0,
                             reservation_status=ReservationStatus.GRANTED,
                             road_id="road_0")
        return agent, state, manager

    @pytest.mark.parametrize("request_id", ["r1", "", None])
    def test_a_late_vehicle_releases_its_tiles_whatever_its_request_id(
        self, request_id
    ):
        from src.state.reservation_status import ReservationStatus

        agent, state, manager = self.agent_holding_tiles(request_id)
        agent.tick(state, 11.0)

        assert manager.active_reservations() == []
        assert state.reservation_status == ReservationStatus.IDLE

    def test_cancelling_with_nothing_to_cancel_reports_that_it_did_nothing(self):
        from src.agents.vehicle.speed_controller import SpeedController
        from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
        from src.agents.vehicle.vehicle_agent import VehicleAgent
        from src.sim_interface.sim_mock import SimMock
        from src.state.tile_grid import TileGrid

        sim = SimMock()
        sim.connect()
        agent = VehicleAgent(
            "car", sim, TrajectoryPlanner(TileGrid(10, 10), 0.05),
            SpeedController(sim),
        )
        assert agent.send_cancel(IntersectionManager("INT_01", FIFOPolicy())) is False


class TestTheDefaultTileGridCoversTheJunction:
    """
    The code default for tile_size_m was 1.5 while the shipped YAML, TileGrid's
    own default and TileGrid's docstring all say 2.2. A run built from defaults
    — or from a config file with no tile_grid section — laid a 15 m grid over
    the 20.8 m junction box netconvert generates. plan_from_path drops every
    sample outside the grid, so the entry and exit of each crossing were never
    reserved at all, and two vehicles could be granted overlapping real space
    with no tile conflict and no warning.
    """

    def test_the_default_matches_the_grid_it_builds(self):
        from src.config.simulation_config import SimulationConfig
        from src.state.tile_grid import TileGrid

        assert SimulationConfig.defaults().tile_size_m == TileGrid().tile_size_m

    def test_the_default_grid_spans_the_junction_box(self):
        from src.config.simulation_config import SimulationConfig

        config = SimulationConfig.defaults()
        junction_box_m = 20.8
        assert config.tile_cols * config.tile_size_m >= junction_box_m
        assert config.tile_rows * config.tile_size_m >= junction_box_m

    def test_the_default_matches_the_shipped_configuration(self):
        from src.config.simulation_config import SimulationConfig

        shipped = SimulationConfig.load("config/simulation_config.yaml")
        assert SimulationConfig.defaults().tile_size_m == shipped.tile_size_m


class TestAnUnroutableVehicleIsFinishedNotStranded:
    """
    register_vehicle_route left `completed` at its False default when the router
    found no path, while the neighbouring branch for a missing endpoint set it
    True. The vehicle could then never request (no current manager), never clear
    (on_vehicle_cleared returns early), and was never despawned — the runner only
    removes routes that report completed. It was ticked for the rest of the run
    and counted by active_vehicle_count() forever.
    """

    @staticmethod
    def disconnected_network():
        from src.network.factory import IntersectionNetworkFactory

        return IntersectionNetworkFactory.build(network_config={
            "intersections": [
                {"id": "A", "x": 0.0, "y": 0.0},
                {"id": "B", "x": 500.0, "y": 0.0},
            ],
            "roads": [],
        })

    def test_a_vehicle_with_no_path_is_marked_complete(self):
        network = self.disconnected_network()
        route = network.register_vehicle_route("v1", 0.0, 0.0, 500.0, 0.0)
        assert route.sequence == []
        assert route.completed is True

    def test_an_unroutable_vehicle_is_not_counted_as_active(self):
        network = self.disconnected_network()
        network.register_vehicle_route("v1", 0.0, 0.0, 500.0, 0.0)
        assert network.active_vehicle_count() == 0

    def test_a_routable_vehicle_is_still_active(self):
        from src.network.factory import IntersectionNetworkFactory

        network = IntersectionNetworkFactory.build()
        route = network.register_vehicle_route("v1", 0.0, 0.0, 100.0, 0.0)
        assert route.sequence
        assert route.completed is False
        assert network.active_vehicle_count() == 1


# Collision counting is covered by TestCollisionsAreCountedAsEvents below. The
# version written here previously summed every rise of the gauge, which counts
# vehicles in collision rather than collisions — a two-car crash added two.


class TestTheEmergencyShareGuardReadsTheEffectivePolicy:
    """
    The guard only fired when --policy fifo was passed explicitly, so with the
    shipped config (scheduling.policy: fifo) `--all --emergency-share 0.3`
    passed validation: 30% of vehicles were spawned as emergency traffic, FIFO
    ignored priority entirely, and the run was filed under "FIFO" as though
    emergency traffic had been exercised.
    """

    @staticmethod
    def config_with(policy: str, share: float):
        from src.config.simulation_config import SimulationConfig

        return SimulationConfig({
            "scheduling": {"policy": policy},
            "vehicle": {"emergency_share": share},
        })

    def test_emergency_traffic_under_fifo_is_rejected(self):
        from main import validate_configuration
        from src.config.config_error import ConfigError

        with pytest.raises(ConfigError, match="fifo"):
            validate_configuration(self.config_with("fifo", 0.3))

    def test_the_default_policy_from_the_shipped_file_is_checked(self):
        """The flag lands in the config, so the check sees it without --policy."""
        from main import build_parser, load_configuration, validate_configuration
        from src.config.config_error import ConfigError

        args = build_parser().parse_args(["--all", "--emergency-share", "0.3"])
        with pytest.raises(ConfigError):
            validate_configuration(load_configuration(args))

    def test_emergency_traffic_under_priority_is_accepted(self):
        from main import validate_configuration

        validate_configuration(self.config_with("priority", 0.3))

    def test_a_fifo_run_without_emergency_traffic_is_accepted(self):
        from main import validate_configuration

        validate_configuration(self.config_with("fifo", 0.0))


@pytest.mark.skipif(
    importlib.util.find_spec("matplotlib") is None,
    reason="matplotlib not installed",
)
class TestPlotsFindTheAimSeriesWhateverThePolicyIsCalled:
    """
    Every figure looked the AIM series up under the literal name "FIFO", but
    main.py labels a priority run "Priority". `--policy priority --plots` built
    all four figures against a series that was not there, each returned None,
    write_all_plots returned [], and main printed nothing at all: the user asked
    for plots, got an empty directory, and got no explanation.
    """

    @staticmethod
    def exporter_for(policy: str):
        from src.analytics.metrics_aggregator import MetricsAggregator
        from src.analytics.results_exporter import ResultsExporter
        from src.analytics.scenario_metrics import ScenarioMetrics

        exporter = ResultsExporter()
        aggregator = MetricsAggregator()
        for scenario in ("Light", "Moderate", "Heavy", "Saturated"):
            for name in (policy, "Webster"):
                run = ScenarioMetrics(
                    scenario_name=scenario, policy_name=name,
                    total_grants=100, total_denials=10, denial_rate=0.1,
                    mean_wait_time=1.5, p95_wait_time=3.0,
                    mean_throughput_vpm=9.0, total_cancellations=2,
                )
                exporter.add_summaries([aggregator.summarise([run] * 3, scenario, name)])
        return exporter

    def test_a_priority_run_still_produces_every_figure(self, tmp_path):
        from src.analytics.kpi_plots import write_all_plots

        written = write_all_plots(
            self.exporter_for("Priority"), str(tmp_path), aim_policy="Priority"
        )
        assert len(written) == 4

    def test_the_aim_series_is_found_without_being_named(self, tmp_path):
        """The only policy that is not the baseline is the one under test."""
        from src.analytics.kpi_plots import write_all_plots

        assert len(write_all_plots(self.exporter_for("Priority"), str(tmp_path))) == 4

    def test_a_fifo_run_is_unaffected(self, tmp_path):
        from src.analytics.kpi_plots import write_all_plots

        assert len(write_all_plots(self.exporter_for("FIFO"), str(tmp_path))) == 4


class TestATimestepNamesTheTickTheClockIsOn:
    """
    Reservation timesteps and expiry were both derived with
    `int(seconds / 0.05)`. 0.05 has no exact binary representation, so the
    truncation lands a tick low for roughly 40% of an accumulated clock: at the
    simulator's own tick 6 the clock reads 0.3, and 0.3/0.05 is 5.999999999999999.

    The same expression appeared in five places fed by different float paths —
    the runner's expiry, the mock driver's arrival, plan_from_path's window — so
    two vehicles whose real occupancies are adjacent could be planned onto
    integer windows shifted by one tick relative to each other and to the expiry
    clock.
    """

    @staticmethod
    def planner(tick_duration: float = 0.05):
        from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
        from src.state.tile_grid import TileGrid

        return TrajectoryPlanner(TileGrid(10, 10), tick_duration)

    def test_every_tick_of_an_accumulated_clock_names_itself(self):
        planner = self.planner()
        clock = 0.0
        wrong = []
        for tick in range(6000):
            if planner.timestep_at(clock) != tick:
                wrong.append((tick, clock))
            clock += 0.05
        assert wrong == [], f"{len(wrong)} ticks misnamed, first {wrong[:3]}"

    def test_ticks_are_named_correctly_for_a_whole_multi_scenario_run(self):
        """
        The clock is not reset between scenarios, so `--all` reaches 2400
        simulated seconds and `--all --repeats 3` reaches 7200. A fixed absolute
        slack on the quotient is overtaken by the clock's own accumulated drift
        partway through: past roughly 657 s every derived tick index went back
        to being one low, so the correction stopped applying for most of a real
        study run.
        """
        planner = self.planner()
        clock = 0.0
        wrong = []
        for tick in range(160_000):          # 8000 simulated seconds
            if planner.timestep_at(clock) != tick:
                wrong.append((tick, clock))
            clock += 0.05
        assert wrong == [], (
            f"{len(wrong)} ticks misnamed, first at t={wrong[0][1]!r}"
        )

    def test_the_tick_the_defect_was_measured_at(self):
        """The simulator's tick 6: an accumulated 0.3, which int() called 5."""
        assert self.planner().timestep_at(0.3) == 6

    def test_time_between_ticks_still_rounds_down(self):
        planner = self.planner()
        assert planner.timestep_at(0.32) == 6
        assert planner.timestep_at(0.349) == 6
        assert planner.timestep_at(0.35) == 7

    def test_the_reserved_window_covers_the_whole_arrival_tolerance(self):
        """
        The padding around a predicted arrival is a duration converted to a
        count of ticks, and truncating that division loses a whole tick at each
        end of every window whenever it lands just under an integer:
        `int(0.15 / 0.05)` is 2, not 3.
        """
        from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
        from src.state.tile_grid import TileGrid

        planner = TrajectoryPlanner(TileGrid(10, 10), 0.05, arrival_tolerance_s=0.15)
        pairs = planner.plan_from_path(
            path=[(-10.0, 0.0), (10.0, 0.0)],
            centre_x=0.0, centre_y=0.0, arrival_time=10.0, speed=8.0,
        )
        assert pairs
        assert min(p.timestep for p in pairs) == planner.timestep_at(10.0) - 3

    def test_a_mock_trajectory_starts_on_the_tick_the_clock_is_on(self):
        from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
        from src.analytics.mock_driver import MockDriver
        from src.network.factory import IntersectionNetworkFactory
        from src.state.reservation_status import ReservationStatus
        from src.state.tile_grid import TileGrid
        from src.state.vehicle_state import VehicleState

        grid = TileGrid(10, 10)
        network = IntersectionNetworkFactory.build()
        driver = MockDriver(network, grid, TrajectoryPlanner(grid, 0.05))
        state = VehicleState("v1", 0.0, 0.0, 0.0, speed=8.0, heading=90.0,
                             reservation_status=ReservationStatus.IDLE)

        trajectory = driver.build_trajectory(
            "v1", state, network.intersection_ids()[0],
            sim_time=0.3, distance_m=0.0, speed=8.0,
        )
        assert min(p.timestep for p in trajectory) == 6


@pytest.mark.skipif(
    importlib.util.find_spec("pygame") is None, reason="pygame not installed"
)
class TestTheVisualiserCountsAVehicleThatAskedOnTickZero:
    """
    `elif v.state == "CLEARING" and v.request_tick` treats tick 0 as "never
    requested". Tick 0 is a legitimate value — at moderate demand times the
    demo multiplier the first spawn can land on tick 0 and request the same
    tick — so that vehicle was never added to the completed count or the
    throughput sparkline, both of which stayed short by one for the session.
    """

    @staticmethod
    def visualize():
        import os
        import sys

        os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
        sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
        import visualize

        return visualize

    def test_a_vehicle_that_never_requested_starts_with_no_request_tick(self):
        visualize = self.visualize()
        vehicle = visualize.SimVehicle(
            vid="V0000", x=0.0, y=0.0, dx=1.0, dy=0.0,
            direction="E", tiles=[], color=(0, 0, 0),
        )
        assert vehicle.request_tick is None

    def test_a_vehicle_granted_on_tick_zero_is_counted_as_completed(self):
        visualize = self.visualize()
        sim = visualize.IntersectionSim(density="light")
        vehicle = visualize.SimVehicle(
            vid="V0000", x=0.0, y=0.0, dx=1.0, dy=0.0,
            direction="E", tiles=[], color=(0, 0, 0),
            state="CLEARING", request_tick=0, done=True,
        )
        sim.vehicles = [vehicle]
        sim._update_vehicles()
        assert sim.completed == 1

    def test_a_vehicle_that_never_requested_is_not_counted(self):
        visualize = self.visualize()
        sim = visualize.IntersectionSim(density="light")
        vehicle = visualize.SimVehicle(
            vid="V0000", x=0.0, y=0.0, dx=1.0, dy=0.0,
            direction="E", tiles=[], color=(0, 0, 0),
            state="CLEARING", done=True,
        )
        sim.vehicles = [vehicle]
        sim._update_vehicles()
        assert sim.completed == 0


@pytest.mark.skipif(
    importlib.util.find_spec("pygame") is None, reason="pygame not installed"
)
class TestTheVisualiserSurvivesAMissingSumolib:
    """
    load_network_topology promises that failure is never fatal — it falls back
    to the built-in ring and says so. It caught (ConfigError, OSError, KeyError,
    ValueError), but SumoNetworkLoader.load() raises RuntimeError when sumolib is
    absent. On a machine with the committed network file and no sumolib —
    requirements.txt lists sumolib and pygame-ce independently — the visualiser
    died with a traceback instead.
    """

    def test_a_loader_that_raises_runtime_error_falls_back_to_the_ring(
        self, monkeypatch, capsys
    ):
        import os
        import sys

        os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
        sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
        import visualize

        class Unloadable:
            def load(self):
                raise RuntimeError("SumoNetworkLoader requires sumolib.")

        monkeypatch.setattr(visualize, "make_topology_loader",
                            lambda **kwargs: Unloadable())
        monkeypatch.setattr(visualize.os.path, "isfile", lambda path: True)

        topology = visualize.load_network_topology()

        assert topology.nodes
        assert "built-in ring" in capsys.readouterr().out


class TestExpiryCostsWhatItFreesNotWhatIsStored:
    """
    release_expired rebuilt a list over the entire table on every tick, at every
    intersection — `[p for p in self._table if p.timestep < current_timestep]`.
    A single live crossing plans hundreds of TileTimePairs, so a busy junction
    holds thousands, and the network purges all four managers on each of 6000
    ticks per scenario across 24 scenarios: hundreds of millions of comparisons
    whose only purpose is to find the handful of keys that just expired. It grew
    with demand exactly where the study needs saturation runs.
    """

    @staticmethod
    def table_with(slot_count: int) -> ReservationTable:
        table = ReservationTable()
        table.reserve("v1", [
            TileTimePair(tile_id=i % 100, timestep=1000 + i)
            for i in range(slot_count)
        ])
        return table

    def test_purging_nothing_does_not_scale_with_the_table(self):
        import time

        def cost(slot_count: int) -> float:
            table = self.table_with(slot_count)
            start = time.perf_counter()
            for _ in range(200):
                table.release_expired(500)
            return time.perf_counter() - start

        small = cost(2_000)
        large = cost(200_000)
        # 100x the slots, none of them expiring. Measured at ~105x before the
        # change; the margin here is deliberately wide so the test fails on a
        # return to full-table scanning and on nothing else.
        assert large < small * 10, (
            f"expiry cost scales with the table: {small:.4f}s vs {large:.4f}s"
        )

    def test_reusing_a_timestep_does_not_grow_the_index(self):
        """
        Dropping an emptied bucket left its heap entry behind, so _occupy could
        no longer tell the tick was already tracked and pushed a duplicate every
        time it was re-reserved. A denied vehicle re-requests each retry window
        and every trajectory spans tens of future ticks, so the heap grew by
        tens of entries per re-request at each of the four managers.
        """
        table = ReservationTable()
        trajectory = [TileTimePair(tile_id=i, timestep=500 + i) for i in range(5)]
        for _ in range(1000):
            table.reserve("v1", trajectory)
            table.release("v1")

        assert table.occupancy() == 0
        assert len(table._timesteps) == 5

    def test_only_the_expired_slots_are_freed(self):
        table = ReservationTable()
        table.reserve("past", [TileTimePair(1, 10), TileTimePair(2, 20)])
        table.reserve("future", [TileTimePair(3, 100)])
        assert table.release_expired(50) == 2
        assert table.vehicles() == ["future"]
        assert table.owner(TileTimePair(3, 100)) == "future"

    def test_a_partly_expired_vehicle_keeps_the_rest(self):
        table = ReservationTable()
        table.reserve("v1", [TileTimePair(1, 10), TileTimePair(2, 100)])
        assert table.release_expired(50) == 1
        assert table.vehicles() == ["v1"]
        assert table.occupancy() == 1

    def test_expiry_after_a_release_frees_nothing_twice(self):
        table = ReservationTable()
        table.reserve("v1", [TileTimePair(1, 10)])
        assert table.release("v1") == 1
        assert table.release_expired(50) == 0
        assert table.occupancy() == 0

    def test_a_timestep_reused_after_being_freed_still_expires(self):
        table = ReservationTable()
        table.reserve("v1", [TileTimePair(1, 10)])
        table.release("v1")
        table.reserve("v2", [TileTimePair(5, 10)])
        assert table.release_expired(50) == 1
        assert table.vehicles() == []

    def test_expiry_after_a_displacement_accounts_for_every_slot(self):
        table = ReservationTable()
        table.reserve("v1", [TileTimePair(1, 10)])
        table.reserve_displacing("v2", [TileTimePair(1, 10)], ["v1"])
        assert table.release_expired(50) == 1
        assert table.occupancy() == 0
        assert table.vehicles() == []

    def test_a_restored_displacement_still_expires(self):
        table = ReservationTable()
        table.reserve("v1", [TileTimePair(1, 10)])
        table.reserve("blocker", [TileTimePair(2, 20)])
        with pytest.raises(RuntimeError):
            table.reserve_displacing(
                "v2", [TileTimePair(1, 10), TileTimePair(2, 20)], ["v1"]
            )
        assert table.owner(TileTimePair(1, 10)) == "v1"
        assert table.release_expired(50) == 2
        assert table.occupancy() == 0

    def test_clear_empties_the_expiry_index_too(self):
        table = ReservationTable()
        table.reserve("v1", [TileTimePair(1, 10)])
        table.clear()
        table.reserve("v2", [TileTimePair(1, 10)])
        assert table.release_expired(50) == 1


class TestPerScenarioStateDoesNotOutliveItsScenario:
    """
    _reset_scenario cleared the agents, the collector, the network, the spawner
    and the priority map — but not the driver's per-vehicle cache, and
    ISimulationDriver had no reset hook at all. MockDriver only pops
    _crossing_ticks when a crossing finishes, so every vehicle destroyed
    mid-crossing left an entry behind for the life of the process, growing
    monotonically over a 24-run sweep.
    """

    @staticmethod
    def mock_driver():
        from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
        from src.analytics.mock_driver import MockDriver
        from src.network.factory import IntersectionNetworkFactory
        from src.state.tile_grid import TileGrid

        grid = TileGrid(10, 10)
        network = IntersectionNetworkFactory.build()
        return MockDriver(network, grid, TrajectoryPlanner(grid, 0.05))

    @staticmethod
    def crossing_state(vehicle_id: str):
        from src.state.reservation_status import ReservationStatus
        from src.state.vehicle_state import VehicleState

        return VehicleState(vehicle_id, 0.0, 0.0, 0.0, speed=8.0, heading=90.0,
                            reservation_status=ReservationStatus.CLEARING,
                            road_id=":MOCK_JUNCTION_0_0")

    def test_a_driver_reset_drops_unfinished_crossings(self):
        driver = self.mock_driver()
        driver.after_agent_tick("v1", self.crossing_state("v1"), "INT_01")
        assert driver._crossing_ticks

        driver.reset()
        assert driver._crossing_ticks == {}

    def test_a_driver_forgets_one_despawned_vehicle(self):
        driver = self.mock_driver()
        driver.after_agent_tick("v1", self.crossing_state("v1"), "INT_01")
        driver.after_agent_tick("v2", self.crossing_state("v2"), "INT_01")

        driver.forget("v1")
        assert set(driver._crossing_ticks) == {"v2"}

    def test_the_base_driver_offers_both_hooks(self):
        """Every backend must answer them, so the runner never type-checks."""
        from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
        from src.analytics.simulation_driver import ISimulationDriver
        from src.state.tile_grid import TileGrid

        class Minimal(ISimulationDriver):
            @property
            def planner(self):
                return TrajectoryPlanner(TileGrid(2, 2), 0.05)

            def distance_to_intersection(self, vehicle_id, state, intersection_id):
                return None

            def build_trajectory(self, vehicle_id, state, intersection_id,
                                 sim_time, distance_m, speed):
                return []

            def arrival_time(self, state, sim_time, distance_m, speed):
                return sim_time

            def after_agent_tick(self, vehicle_id, state, intersection_id):
                return None

            def after_clearance(self, vehicle_id, state, route):
                return None

        driver = Minimal()
        driver.reset()
        driver.forget("v1")

    def test_a_second_scenario_starts_with_no_crossings_carried_over(self):
        """
        The wiring, through the runner. Reaches into the cache directly: it has
        no reader of its own, and the whole defect is that nothing emptied it.

        The SpeedController once kept a matching per-vehicle map. It is gone
        rather than pruned: nothing ever read it.
        """
        import contextlib
        import io

        from src.analytics.scenario_runner import make_scenario_runner
        from src.analytics.traffic_density import TrafficDensity
        from src.config.simulation_config import SimulationConfig

        runner = make_scenario_runner(
            SimulationConfig({"scenario": {"duration_seconds": 20}}), use_sumo=False
        )
        with contextlib.redirect_stdout(io.StringIO()):
            runner.run_scenario(TrafficDensity.HEAVY, "FIFO")
        assert runner._driver._crossing_ticks, (
            "the run left nothing mid-crossing, so this proves nothing"
        )

        runner._reset_scenario(spawn_rate=0.1)
        assert runner._driver._crossing_ticks == {}
        runner.disconnect()


class TestOneDefinitionOfTheVehicleBeingPlannedFor:
    """
    4.5 m by 2.0 m was written out in four places — the planner, the SUMO
    driver, the runner's request, and a pair of constants in simulation_driver
    that nothing in that module referenced at all. All four have to match the
    aim_vehicle vType in sumo/routes.rou.xml, and nothing checked that they did.
    """

    def test_the_request_the_runner_sends_uses_the_shared_dimensions(self):
        from src.analytics.scenario_runner import make_scenario_runner
        from src.analytics.traffic_density import TrafficDensity
        from src.config.simulation_config import SimulationConfig
        from src.state.vehicle_dimensions import (
            DEFAULT_VEHICLE_LENGTH_M,
            DEFAULT_VEHICLE_WIDTH_M,
        )

        runner = make_scenario_runner(
            SimulationConfig({"scenario": {"duration_seconds": 15}}), use_sumo=False
        )
        seen = set()

        def handler(request, current_time):
            seen.add((request.length, request.width))
            return runner.network.handle_request(request, current_time)

        runner.run_scenario(TrafficDensity.MODERATE, "FIFO", request_handler=handler)
        runner.disconnect()

        assert seen == {(DEFAULT_VEHICLE_LENGTH_M, DEFAULT_VEHICLE_WIDTH_M)}

    def test_the_dimensions_match_the_simulated_vehicle(self):
        """The vType SUMO actually drives, read from the route file."""
        import re

        from src.state.vehicle_dimensions import (
            DEFAULT_VEHICLE_LENGTH_M,
            DEFAULT_VEHICLE_WIDTH_M,
        )

        with open("sumo/routes.rou.xml") as handle:
            routes = handle.read()
        block = routes[routes.index('id="aim_vehicle"'):][:400]
        assert float(re.search(r'length="([\d.]+)"', block).group(1)) == (
            DEFAULT_VEHICLE_LENGTH_M
        )
        assert float(re.search(r'width="([\d.]+)"', block).group(1)) == (
            DEFAULT_VEHICLE_WIDTH_M
        )


class TestTheReservationStatesAreTheOnesAVehicleReaches:
    """
    ReservationStatus.REQUESTING was compared against in VehicleAgent.tick and
    assigned by nothing: the manager answers within the tick the request is
    made, so no vehicle is ever observably pending. The branch was unreachable
    and the enum member documented a state the FSM cannot be in.
    """

    def test_no_state_exists_that_nothing_can_assign(self):
        from src.state.reservation_status import ReservationStatus

        assert {status.name for status in ReservationStatus} == {
            "IDLE", "GRANTED", "DENIED", "CLEARING",
        }


class TestTheSignalIsTimedForTheTrafficThatReachesIt:
    """
    WebsterBaseline was calibrated with the network-wide spawn rate as though it
    were one junction's demand. Every route on the shipped ring is two junctions
    long across four junctions, so a junction actually sees half the spawn rate:
    Y, and with it the cycle length, came out about double. Baseline queueing
    delay scales with cycle length, so the headline AIM-vs-signal comparison was
    measured against a signal timed for twice the traffic it was given.
    """

    @staticmethod
    def runner(duration: int = 5):
        from src.analytics.scenario_runner import make_scenario_runner
        from src.config.simulation_config import SimulationConfig

        return make_scenario_runner(
            SimulationConfig({"scenario": {"duration_seconds": duration}}),
            use_sumo=False,
        )

    def test_the_ring_delivers_half_the_spawn_rate_to_each_junction(self):
        runner = self.runner()
        try:
            assert runner.junction_demand_ratio == pytest.approx(0.5)
        finally:
            runner.disconnect()

    def test_the_junction_rate_is_the_spawn_rate_scaled_by_that_share(self):
        from src.analytics.traffic_density import TrafficDensity

        runner = self.runner()
        try:
            network_rate = runner.spawn_rate_for(TrafficDensity.SATURATED)
            junction_rate = runner.junction_arrival_rate_for(TrafficDensity.SATURATED)
            assert junction_rate == pytest.approx(network_rate * 0.5)
        finally:
            runner.disconnect()

    def test_the_baseline_main_builds_is_timed_for_one_junction(self):
        from src.analytics.baseline import WebsterBaseline
        from src.analytics.traffic_density import TrafficDensity
        from main import baseline_for

        runner = self.runner()
        try:
            handler = baseline_for(runner, TrafficDensity.SATURATED)
            expected = WebsterBaseline(
                runner.junction_arrival_rate_for(TrafficDensity.SATURATED)
            )
            assert handler.__self__.cycle_length == pytest.approx(
                expected.cycle_length
            )
        finally:
            runner.disconnect()

    def test_a_junction_on_every_route_still_sees_the_whole_rate(self):
        """A single-junction network has no such division to make."""
        from src.analytics.scenario_runner import ScenarioRunner
        from src.analytics.spawn_config import SpawnConfig
        from src.network.factory import IntersectionNetworkFactory
        from src.sim_interface.sim_mock import SimMock
        from src.sim_interface.world_state_provider import WorldStateProvider

        sim = SimMock()
        sim.connect()
        network = IntersectionNetworkFactory.build(network_config={
            "intersections": [{"id": "SOLO", "x": 0.0, "y": 0.0}],
            "roads": [],
        })
        runner = ScenarioRunner(
            sim=sim, network=network,
            world_state_provider=WorldStateProvider(sim),
            scenario_duration_s=1,
            spawn_configs=[SpawnConfig(-50.0, 0.0, 50.0, 0.0, 0)],
        )
        assert runner.junction_demand_ratio == pytest.approx(1.0)


class TestAMockVehicleApproachesEveryJunction:
    """
    after_clearance teleported the vehicle onto the next intersection's exact
    centre, so distance_to_intersection was 0 for its second and later junctions:
    no approach, no braking, and an arrival prediction with nothing to be late
    against. Measured over a 60 s Heavy mock run, 238 of 259 approach
    measurements read 0.0 m against 21 at the intended 50 m — most crossings in
    the mode CI and every `--mock` figure measure were free ones.
    """

    def test_a_cleared_vehicle_is_placed_an_approach_away_from_the_next_junction(self):
        from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
        from src.analytics.mock_driver import MockDriver
        from src.network.factory import IntersectionNetworkFactory
        from src.state.reservation_status import ReservationStatus
        from src.state.tile_grid import TileGrid
        from src.state.vehicle_state import VehicleState

        grid = TileGrid(10, 10)
        network = IntersectionNetworkFactory.build()
        driver = MockDriver(network, grid, TrajectoryPlanner(grid, 0.05),
                            approach_distance_m=50.0)
        route = network.register_vehicle_route("v1", -50.0, 0.0, 150.0, 0.0)
        assert len(route.sequence) == 2
        route.advance()

        state = VehicleState("v1", 0.0, 0.0, 0.0, speed=8.0, heading=90.0,
                             reservation_status=ReservationStatus.IDLE)
        driver.after_clearance("v1", state, route)

        distance = driver.distance_to_intersection(
            "v1", state, route.current_intersection_id
        )
        assert distance == pytest.approx(50.0)

    def test_no_crossing_in_a_run_starts_from_zero_distance(self):
        import contextlib
        import io
        from collections import Counter

        from src.analytics.scenario_runner import make_scenario_runner
        from src.analytics.traffic_density import TrafficDensity
        from src.config.simulation_config import SimulationConfig

        runner = make_scenario_runner(
            SimulationConfig({"scenario": {"duration_seconds": 60}}), use_sumo=False
        )
        seen = []
        original = runner._driver.distance_to_intersection

        def spy(vehicle_id, state, intersection_id):
            distance = original(vehicle_id, state, intersection_id)
            if distance is not None:
                seen.append(round(distance, 2))
            return distance

        runner._driver.distance_to_intersection = spy
        with contextlib.redirect_stdout(io.StringIO()):
            runner.run_scenario(TrafficDensity.HEAVY, "FIFO")
        runner.disconnect()

        assert seen
        assert Counter(seen)[0.0] == 0, (
            f"crossings measured from zero distance: {Counter(seen).most_common(3)}"
        )


class TestAScenarioThatAsksForNothingSaysSo:
    """
    Mock vehicles spawn at a fixed 50 m and never move, so the approach guard
    passes only by an exact-zero margin. Any configured approach_distance_m
    below 50 produced a run with no requests at all: grants 0, denials 0,
    throughput 0, a full CSV of zeros, and not one line of output — a zero mean
    wait reads on the plots as AIM's best possible result.
    """

    def test_a_run_with_no_requests_is_reported(self, capsys):
        from src.analytics.scenario_runner import make_scenario_runner
        from src.analytics.traffic_density import TrafficDensity
        from src.config.simulation_config import SimulationConfig

        runner = make_scenario_runner(SimulationConfig({
            "scenario": {"duration_seconds": 30},
            "vehicle": {"approach_distance_m": 45.0},
        }), use_sumo=False)
        metrics = runner.run_scenario(TrafficDensity.HEAVY, "FIFO")
        runner.disconnect()

        assert metrics.total_grants == 0
        output = capsys.readouterr().out
        assert "no reservation request" in output
        assert "approach_distance_m" in output

    def test_a_normal_run_says_nothing(self, capsys):
        from src.analytics.scenario_runner import make_scenario_runner
        from src.analytics.traffic_density import TrafficDensity
        from src.config.simulation_config import SimulationConfig

        runner = make_scenario_runner(
            SimulationConfig({"scenario": {"duration_seconds": 30}}), use_sumo=False
        )
        runner.run_scenario(TrafficDensity.HEAVY, "FIFO")
        runner.disconnect()

        assert "no reservation request" not in capsys.readouterr().out


class TestSimulatorAndDatasetFailuresAreReportedNotRaised:
    """
    main() promises a one-line '[main] ...' report and exit 2 for a run that
    cannot start. It caught only ConfigError, but the SUMO path raises
    RuntimeError for the two commonest first-run failures — the Python packages
    absent, the binary not on PATH — and the calibrated replay raises KeyError
    for an hour the dataset has no row for. Both escaped as tracebacks, and
    scripts/visualize.py had just been taught to survive the RuntimeError case,
    so the two entry points disagreed about the same failure.
    """

    @staticmethod
    def args(*argv):
        from main import build_parser

        return build_parser().parse_args(list(argv))

    def test_a_simulator_that_will_not_start_exits_with_a_report(
        self, monkeypatch, capsys
    ):
        import main

        def refuse(*_args, **_kwargs):
            raise RuntimeError("SUMO Python packages not found")

        monkeypatch.setattr(main, "make_scenario_runner", refuse)
        monkeypatch.setattr("sys.argv", ["main.py", "--all"])

        with pytest.raises(SystemExit) as exit_info:
            main.main()

        assert exit_info.value.code == 2
        assert "Could not start the simulator" in capsys.readouterr().err

    @staticmethod
    def partial_dataset(tmp_path):
        """A user-supplied dataset covering only part of the day."""
        from src.config.simulation_config import SimulationConfig

        csv = tmp_path / "volumes.csv"
        csv.write_text("hour,vehicles_per_hour\n8,900\n17,1050\n")
        return SimulationConfig({"traffic_volume_csv": str(csv)})

    def test_an_hour_outside_the_dataset_is_a_configuration_problem(self, tmp_path):
        from main import run_calibrated
        from src.config.config_error import ConfigError

        with pytest.raises(ConfigError, match="no row for hour"):
            run_calibrated(None, None, self.args("--hour", "5"),
                           self.partial_dataset(tmp_path), "FIFO")

    def test_the_message_lists_the_hours_that_are_covered(self, tmp_path):
        from main import run_calibrated
        from src.config.config_error import ConfigError

        with pytest.raises(ConfigError, match="08, 17"):
            run_calibrated(None, None, self.args("--hour", "5"),
                           self.partial_dataset(tmp_path), "FIFO")

    def test_the_dataset_reports_the_hours_it_holds(self):
        from src.state.hourly_volume import HourlyVolume
        from src.state.traffic_volume_config import TrafficVolumeConfig

        volumes = TrafficVolumeConfig(volumes=[
            HourlyVolume(hour=17, vehicles_per_hour=1050),
            HourlyVolume(hour=8, vehicles_per_hour=900),
        ])
        assert volumes.hours() == [8, 17]


class TestADisplacedVehicleKeepsItsAccumulatedWait:
    """
    on_preempted dropped the grant without invoking the cancel observer, so the
    displaced vehicle's negotiation clock was never reopened and the
    displacement was never counted as a cancellation. The vehicle re-requested,
    DataCollector recorded that later moment as the start of a fresh wait, and
    the seconds it had already spent negotiating vanished. notify_cancel's own
    docstring says this reopening 'is where the baseline's queueing delay went'.
    """

    @staticmethod
    def agent_and_state():
        from src.agents.vehicle.speed_controller import SpeedController
        from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
        from src.agents.vehicle.vehicle_agent import VehicleAgent
        from src.sim_interface.sim_mock import SimMock
        from src.state.reservation_status import ReservationStatus
        from src.state.tile_grid import TileGrid
        from src.state.vehicle_state import VehicleState

        sim = SimMock()
        sim.connect()
        agent = VehicleAgent(
            "car", sim, TrajectoryPlanner(TileGrid(10, 10), 0.05),
            SpeedController(sim),
        )
        agent.on_grant(ReservationGrant(
            vehicle_id="car", request_id="r1", confirmed_arrival_time=12.0,
            speed_profile=[8.0], reserved_tiles=[TileTimePair(1, 240)],
        ))
        state = VehicleState("car", 0.0, 0.0, 0.0, speed=8.0, heading=90.0,
                             reservation_status=ReservationStatus.GRANTED,
                             road_id="road_0")
        return agent, state

    def test_being_displaced_announces_a_cancellation(self):
        agent, state = self.agent_and_state()
        seen = []
        agent.set_cancel_observer(seen.append)

        agent.on_preempted(state)

        assert [cancel.vehicle_id for cancel in seen] == ["car"]
        assert seen[0].reason == "preempted"

    def test_a_vehicle_already_crossing_announces_nothing(self):
        """It keeps its grant, so there is nothing to report."""
        agent, state = self.agent_and_state()
        state.road_id = ":MOCK_JUNCTION_0_0"
        seen = []
        agent.set_cancel_observer(seen.append)

        agent.on_preempted(state)

        assert seen == []

    def test_the_wait_that_was_already_accumulated_survives(self):
        from src.analytics.data_collector import DataCollector

        collector = DataCollector()
        agent, state = self.agent_and_state()
        agent.set_cancel_observer(collector.notify_cancel)

        collector.notify_request("car", 10.0)
        collector.notify_grant(ReservationGrant(
            vehicle_id="car", request_id="r1", confirmed_arrival_time=12.0,
            speed_profile=[8.0], reserved_tiles=[TileTimePair(1, 240)],
        ), 10.0)
        agent.on_preempted(state)

        collector.notify_request("car", 13.0)
        collector.notify_grant(ReservationGrant(
            vehicle_id="car", request_id="r2", confirmed_arrival_time=15.0,
            speed_profile=[8.0], reserved_tiles=[TileTimePair(2, 300)],
        ), 13.0)

        assert collector.grants[-1].wait_time == pytest.approx(3.0)
        assert len(collector.cancellations) == 1


class TestARefusedRequestNeverStrandsTiles:
    """
    The manager's race branch kept the policy record for a requester that still
    held tiles — but the deny it returns makes VehicleAgent.on_deny clear
    _current_grant, after which send_cancel has nothing to release. The vehicle
    then braked at the stop line while holding a live reservation nobody could
    free until it expired. A vehicle only re-requests while IDLE, so it is not
    crossing and its stale reservation can go; one that has committed to the
    junction is left alone.
    """

    class MissesOneConflict(PriorityPolicy):
        """A policy whose conflict check goes stale — the manager's race path."""

        blind = False

        def evaluate(self, request, table, current_time):
            if self.blind:
                self.blind = False
                return self._grant(request)
            return super().evaluate(request, table, current_time)

    def race(self, commit: bool = False):
        manager = IntersectionManager("INT_01", self.MissesOneConflict())
        a_tiles = [TileTimePair(1, 10)]
        b_tiles = [TileTimePair(2, 11)]
        manager.handle_request(request_for("A", a_tiles), 0.0)
        manager.handle_request(request_for("B", b_tiles), 0.0)
        if commit:
            manager.mark_committed("A")
        manager._policy.blind = True
        denied = manager.handle_request(request_for("A", a_tiles + b_tiles), 0.1)
        return manager, denied

    def test_a_race_lost_request_leaves_nothing_reserved_for_the_requester(self):
        manager, denied = self.race()
        assert isinstance(denied, ReservationDeny)
        assert manager.active_reservations() == ["B"]

    def test_a_committed_vehicle_keeps_what_it_is_crossing_on(self):
        manager, denied = self.race(commit=True)
        assert isinstance(denied, ReservationDeny)
        assert sorted(manager.active_reservations()) == ["A", "B"]

    def test_a_policy_reports_whether_it_has_committed_a_vehicle(self):
        policy = PriorityPolicy()
        assert policy.is_committed("A") is False
        policy.mark_committed("A")
        assert policy.is_committed("A") is True

    def test_a_policy_with_no_commitment_rule_says_no(self):
        assert FIFOPolicy().is_committed("A") is False


class TestConflictAndItsOwnerAreReadTogether:
    """
    find_first_conflict took the table's lock twice — once to find the slot, once
    to ask who owns it — and returned 'no conflict' if the slot was released in
    between, which FIFOPolicy turns into a grant over a trajectory that
    genuinely conflicted when it was checked. owners_along was consolidated into
    a single locked pass for this reason; this one was not.
    """

    def test_the_table_answers_slot_and_owner_in_one_call(self):
        table = ReservationTable()
        table.reserve("v1", [TileTimePair(3, 5), TileTimePair(4, 6)])
        assert table.find_conflicting_slot([TileTimePair(4, 6)]) == (
            TileTimePair(4, 6), "v1"
        )

    def test_a_free_trajectory_reports_no_slot(self):
        table = ReservationTable()
        assert table.find_conflicting_slot([TileTimePair(1, 1)]) is None

    def test_the_requester_is_excluded(self):
        table = ReservationTable()
        table.reserve("v1", [TileTimePair(3, 5)])
        assert table.find_conflicting_slot(
            [TileTimePair(3, 5)], ignore_vehicle_id="v1"
        ) is None

    def test_the_detector_takes_the_lock_once(self):
        """A release between two lookups must not turn a conflict into a grant."""
        from src.agents.intersection.conflict_detector import ConflictDetector

        table = ReservationTable()
        table.reserve("v1", [TileTimePair(3, 5)])
        calls = []
        original = table.owner

        def counted(pair):
            calls.append(pair)
            return original(pair)

        table.owner = counted
        result = ConflictDetector().find_first_conflict([TileTimePair(3, 5)], table)

        assert result == (TileTimePair(3, 5), "v1")
        assert calls == [], "the owner was looked up in a second locked call"


class TestARefusedVehicleRetriesAfterTheConfiguredBuffer:
    """
    earliest_retry_time was anchored to the predicted arrival rather than to the
    current time, so the effective deadband was travel_time + retry_buffer and
    varied by an order of magnitude with distance from the junction. With the
    shipped 1.0 s buffer, a vehicle refused 50 m out at rest was held DENIED for
    8.79 s even if the conflicting reservation expired 0.2 s later.
    """

    @pytest.mark.parametrize("policy_class", [FIFOPolicy, PriorityPolicy])
    def test_the_retry_window_opens_a_buffer_after_the_refusal(self, policy_class):
        table = ReservationTable()
        table.reserve("blocker", [TileTimePair(1, 10)])
        policy = policy_class(retry_buffer_seconds=1.0)

        deny = policy.evaluate(
            request_for("v1", [TileTimePair(1, 10)], arrival_time=57.8),
            table, current_time=50.0,
        )
        assert isinstance(deny, ReservationDeny)
        assert deny.earliest_retry_time == pytest.approx(51.0)

    @pytest.mark.parametrize("policy_class", [FIFOPolicy, PriorityPolicy])
    def test_the_window_does_not_depend_on_how_far_away_the_vehicle_is(
        self, policy_class
    ):
        table = ReservationTable()
        table.reserve("blocker", [TileTimePair(1, 10)])
        policy = policy_class(retry_buffer_seconds=1.0)

        near = policy.evaluate(
            request_for("v1", [TileTimePair(1, 10)], arrival_time=50.0),
            table, current_time=50.0,
        )
        far = policy.evaluate(
            request_for("v2", [TileTimePair(1, 10)], arrival_time=57.8),
            table, current_time=50.0,
        )
        assert near.earliest_retry_time == pytest.approx(far.earliest_retry_time)


class TestDisplacedVehiclesAreStillToldWithinTheTick:
    """
    _notify_preempted_vehicles was called once per agent inside the tick loop
    and again after it. Only a request can produce a displacement, and the
    in-loop call runs immediately after the request for the same agent, so the
    trailing call could never find anything — while the in-loop call drained
    every manager in the network for every vehicle, every tick, to answer a
    question only ever non-empty for the agent that just asked.

    Draining the one manager that agent requested from does the same work, and
    this is the property that has to survive it: a displaced vehicle hears about
    it in the tick it happened.
    """

    def test_a_run_with_emergency_traffic_delivers_its_displacements(self, capsys):
        from src.agents.vehicle.vehicle_agent import VehicleAgent
        from src.analytics.scenario_runner import ScenarioRunner
        from src.analytics.traffic_density import TrafficDensity
        from src.network.factory import IntersectionNetworkFactory
        from src.sim_interface.sim_mock import SimMock
        from src.sim_interface.world_state_provider import WorldStateProvider

        sim = SimMock()
        sim.connect()
        base = dict(zip(TrafficDensity, (200 / 3600, 500 / 3600, 900 / 3600, 1200 / 3600)))
        runner = ScenarioRunner(
            sim=sim,
            network=IntersectionNetworkFactory.build(policy_factory=PriorityPolicy),
            world_state_provider=WorldStateProvider(sim),
            tick_rate=20, scenario_duration_s=60, rng_seed=42,
            emergency_share=0.3,
            density_spawn_rates={d: r * 20 for d, r in base.items()},
        )

        told = []
        original = VehicleAgent.on_preempted

        def watched(self, state):
            told.append(self.vehicle_id)
            return original(self, state)

        VehicleAgent.on_preempted = watched
        try:
            runner.run_scenario(TrafficDensity.SATURATED, "Priority")
        finally:
            VehicleAgent.on_preempted = original
        capsys.readouterr()

        assert told, "no displaced vehicle was ever notified"

    def test_nothing_is_left_undelivered_at_the_end_of_a_tick(self):
        """
        The network's record is drained by the notification, so a tick that
        displaced someone leaves nothing behind for a later one to find.
        """
        import contextlib
        import io

        from src.analytics.scenario_runner import ScenarioRunner
        from src.analytics.traffic_density import TrafficDensity
        from src.network.factory import IntersectionNetworkFactory
        from src.sim_interface.sim_mock import SimMock
        from src.sim_interface.world_state_provider import WorldStateProvider

        sim = SimMock()
        sim.connect()
        base = dict(zip(TrafficDensity, (200 / 3600, 500 / 3600, 900 / 3600, 1200 / 3600)))
        runner = ScenarioRunner(
            sim=sim,
            network=IntersectionNetworkFactory.build(policy_factory=PriorityPolicy),
            world_state_provider=WorldStateProvider(sim),
            tick_rate=20, scenario_duration_s=30, rng_seed=42,
            emergency_share=0.3,
            density_spawn_rates={d: r * 20 for d, r in base.items()},
        )
        with contextlib.redirect_stdout(io.StringIO()):
            runner.run_scenario(TrafficDensity.SATURATED, "Priority")

        assert runner.network.drain_preemptions() == []


@pytest.mark.skipif(
    importlib.util.find_spec("pygame") is None, reason="pygame not installed"
)
class TestTheVisualiserReleasesAClearedVehicleOnce:
    """
    The clearing path called handle_cancel and then on_vehicle_cleared for the
    same vehicle. Both route to IntersectionManager._release_vehicle, so the
    second was a guaranteed no-op, and the ReservationCancel built to reach the
    first was observed by nothing — the visualiser's collector is fed only
    notify_request/grant/deny.
    """

    @staticmethod
    def visualize():
        import os
        import sys

        os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
        sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
        import visualize

        return visualize

    def test_a_cleared_vehicle_leaves_no_reservation_behind(self):
        visualize = self.visualize()
        sim = visualize.IntersectionSim(density="saturated")
        for _ in range(2000):
            sim.step()
        live = {v.vid for v in sim.vehicles}
        assert not set(sim.manager.active_reservations()) - live, (
            "reservations survive vehicles that have left"
        )

    def test_clearance_alone_frees_the_tiles(self):
        visualize = self.visualize()
        sim = visualize.IntersectionSim(density="light")
        from src.protocol.reservation_request import ReservationRequest
        from src.state.tile_time_pair import TileTimePair

        sim.manager.handle_request(ReservationRequest(
            vehicle_id="V9999", length=4.5, width=2.0, arrival_time=1.0,
            speed=8.0, trajectory=[TileTimePair(1, 10)],
        ), 0.0)
        assert sim.manager.active_reservations() == ["V9999"]

        sim.manager.on_vehicle_cleared("V9999")
        assert sim.manager.active_reservations() == []


class TestOnlyTheManagerThatWasAskedIsDrained:
    """
    _notify_preempted_vehicles was given a manager to drain, with None meaning
    'drain the whole network' — but _maybe_send_request returns None for every
    agent that did not request, which is most of them. The expensive path
    therefore ran on the majority of agent-ticks, exactly what the method's own
    docstring argues against. Measured on a 30 s Heavy run: 2480 network-wide
    drains against 17 targeted ones.
    """

    def test_a_tick_without_a_request_drains_nothing(self):
        import contextlib
        import io

        from src.analytics.scenario_runner import ScenarioRunner, make_scenario_runner
        from src.analytics.traffic_density import TrafficDensity
        from src.config.simulation_config import SimulationConfig

        runner = make_scenario_runner(
            SimulationConfig({"scenario": {"duration_seconds": 30}}), use_sumo=False
        )
        drained = []
        original = ScenarioRunner._notify_preempted_vehicles

        def counted(self, manager):
            drained.append(manager)
            return original(self, manager)

        ScenarioRunner._notify_preempted_vehicles = counted
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                runner.run_scenario(TrafficDensity.HEAVY, "FIFO")
        finally:
            ScenarioRunner._notify_preempted_vehicles = original
            runner.disconnect()

        assert drained, "no agent ticks were observed"
        assert all(manager is not None for manager in drained), (
            f"{sum(m is None for m in drained)} of {len(drained)} drains had no "
            f"manager to ask, so they swept the whole network"
        )

    def test_a_displacement_is_still_delivered(self):
        """The property the narrowing must not cost."""
        import contextlib
        import io

        from src.agents.vehicle.vehicle_agent import VehicleAgent
        from src.analytics.scenario_runner import ScenarioRunner
        from src.analytics.traffic_density import TrafficDensity
        from src.network.factory import IntersectionNetworkFactory
        from src.sim_interface.sim_mock import SimMock
        from src.sim_interface.world_state_provider import WorldStateProvider

        sim = SimMock()
        sim.connect()
        base = dict(zip(TrafficDensity, (200 / 3600, 500 / 3600, 900 / 3600, 1200 / 3600)))
        runner = ScenarioRunner(
            sim=sim,
            network=IntersectionNetworkFactory.build(policy_factory=PriorityPolicy),
            world_state_provider=WorldStateProvider(sim),
            tick_rate=20, scenario_duration_s=60, rng_seed=42, emergency_share=0.3,
            density_spawn_rates={d: r * 20 for d, r in base.items()},
        )
        told = []
        original = VehicleAgent.on_preempted

        def watched(self, state):
            told.append(self.vehicle_id)
            return original(self, state)

        VehicleAgent.on_preempted = watched
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                runner.run_scenario(TrafficDensity.SATURATED, "Priority")
        finally:
            VehicleAgent.on_preempted = original

        assert told
        assert runner.network.drain_preemptions() == []


class TestTheApproachTestIsNotAFloatingPointKnifeEdge:
    """
    The approach check is `dist > approach_distance_m`, and the mock places
    every vehicle at exactly that distance — a fresh one from the spawn
    coordinates, a cleared one from after_clearance's offset. It passes only by
    an exact-zero margin. Any topology whose geometry makes the offset inexact
    turns 50.0000000001 > 50.0 into True for every vehicle, and the run reports
    zero grants, zero denials and a zero mean wait.
    """

    @staticmethod
    def runner_on(spacing: float, approach: float = 50.0):
        from src.analytics.scenario_runner import make_scenario_runner
        from src.config.simulation_config import SimulationConfig

        return make_scenario_runner(SimulationConfig({
            "scenario": {"duration_seconds": 30},
            "vehicle": {"approach_distance_m": approach},
            "network": {
                "intersections": [
                    {"id": "INT_01", "x": 0.0, "y": 0.0},
                    {"id": "INT_02", "x": spacing, "y": 0.0},
                ],
                "roads": [
                    {"from": "INT_01", "to": "INT_02", "length_m": spacing},
                    {"from": "INT_02", "to": "INT_01", "length_m": spacing},
                ],
            },
        }), use_sumo=False)

    def test_a_distance_a_hair_over_the_threshold_still_requests(self):
        runner = self.runner_on(100.0)
        try:
            assert runner._within_approach(50.0 + 1e-12) is True
            assert runner._within_approach(50.0) is True
        finally:
            runner.disconnect()

    def test_a_genuinely_distant_vehicle_still_waits(self):
        runner = self.runner_on(100.0)
        try:
            assert runner._within_approach(50.01) is False
            assert runner._within_approach(90.0) is False
        finally:
            runner.disconnect()

    def test_an_inexact_offset_does_not_silence_a_whole_run(self, capsys):
        """
        A road whose length is not exactly representable puts every cleared
        vehicle a fraction of a micron the wrong side of the threshold.
        """
        from src.analytics.traffic_density import TrafficDensity

        runner = self.runner_on(0.1 * 3)        # 0.30000000000000004 m spacing
        metrics = runner.run_scenario(TrafficDensity.HEAVY, "FIFO")
        runner.disconnect()
        capsys.readouterr()

        assert metrics.total_grants > 0


class TestEachApproachCrossesItsOwnSpaceInMockRuns:
    """
    MockDriver handed every vehicle the same entry and exit tile — corner (0,0)
    to corner (rows-1, cols-1) — regardless of approach, heading or turn. All
    four compass headings reserved the identical diagonal
    [0, 11, 22, 33, 44, 55, 66, 77, 88, 99], so two vehicles on non-conflicting
    arms always conflicted and `--mock` measured a single-server queue rather
    than a reservation grid. Its denial rate and throughput could not be
    compared with a SUMO run.
    """

    @staticmethod
    def driver(rows: int = 10, cols: int = 10):
        from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
        from src.analytics.mock_driver import MockDriver
        from src.network.factory import IntersectionNetworkFactory
        from src.state.tile_grid import TileGrid

        grid = TileGrid(rows, cols)
        network = IntersectionNetworkFactory.build()
        return MockDriver(network, grid, TrajectoryPlanner(grid, 0.05))

    def tiles_for(self, driver, heading: float) -> set:
        from src.state.vehicle_state import VehicleState

        state = VehicleState("v", 0.0, 0.0, 0.0, speed=8.0, heading=heading)
        trajectory = driver.build_trajectory("v", state, "INT_01", 0.0, 50.0, 8.0)
        return {pair.tile_id for pair in trajectory}

    def test_the_four_approaches_reserve_four_different_paths(self):
        driver = self.driver()
        paths = {
            heading: frozenset(self.tiles_for(driver, heading))
            for heading in (0.0, 90.0, 180.0, 270.0)
        }
        assert len(set(paths.values())) == 4

    def test_opposing_through_movements_do_not_conflict(self):
        driver = self.driver()
        assert not self.tiles_for(driver, 0.0) & self.tiles_for(driver, 180.0)
        assert not self.tiles_for(driver, 90.0) & self.tiles_for(driver, 270.0)

    @pytest.mark.parametrize("crossing", [(0.0, 90.0), (0.0, 270.0),
                                          (180.0, 90.0), (180.0, 270.0)])
    def test_crossing_movements_still_conflict(self, crossing):
        driver = self.driver()
        first, second = crossing
        assert self.tiles_for(driver, first) & self.tiles_for(driver, second)

    def test_a_mock_run_denies_less_than_a_single_server_queue_would(self):
        """
        The measurable consequence: with four independent paths, vehicles on
        non-conflicting arms are granted together.
        """
        import contextlib
        import io

        from src.analytics.scenario_runner import make_scenario_runner
        from src.analytics.traffic_density import TrafficDensity
        from src.config.simulation_config import SimulationConfig

        runner = make_scenario_runner(
            SimulationConfig({"scenario": {"duration_seconds": 60}}), use_sumo=False
        )
        with contextlib.redirect_stdout(io.StringIO()):
            metrics = runner.run_scenario(TrafficDensity.SATURATED, "FIFO")
        runner.disconnect()

        assert metrics.total_grants > 0
        assert metrics.denial_rate < 0.5


class TestAMockCrossingLastsAsLongAsItsReservation:
    """
    A mock vehicle occupied the junction for a fixed 55 ticks — derived from the
    grid span at a hardcoded 8 m/s — while its reservation window could be as
    short as 37. For the difference it stood on tiles release_expired had
    already purged, and under FIFO a second vehicle could be granted the same
    space and teleported on top of it. The mock has no collision detection, so
    this inflated throughput silently.
    """

    @staticmethod
    def driver_and_state(speed: float):
        from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
        from src.analytics.mock_driver import MockDriver
        from src.network.factory import IntersectionNetworkFactory
        from src.state.reservation_status import ReservationStatus
        from src.state.tile_grid import TileGrid
        from src.state.vehicle_state import VehicleState

        grid = TileGrid(10, 10)
        network = IntersectionNetworkFactory.build()
        driver = MockDriver(network, grid, TrajectoryPlanner(grid, 0.05))
        state = VehicleState("v", 0.0, 0.0, 0.0, speed=speed, heading=90.0,
                             reservation_status=ReservationStatus.GRANTED)
        return driver, state

    @pytest.mark.parametrize("speed", [13.71, 8.0, 5.0])
    def test_the_vehicle_leaves_when_its_reservation_does(self, speed):
        from src.state.reservation_status import ReservationStatus

        driver, state = self.driver_and_state(speed)
        trajectory = driver.build_trajectory("v", state, "INT_01", 0.0, 0.0, speed)
        arrival = driver.planner.timestep_at(
            driver.arrival_time(state, 0.0, 0.0, speed)
        )
        window = max(pair.timestep for pair in trajectory) - arrival

        state.late_arrival_delta = 0.0
        driver.after_agent_tick("v", state, "INT_01")     # enters the junction
        assert state.is_in_junction

        inside = 0
        while state.is_in_junction and inside < 500:
            driver.after_agent_tick("v", state, "INT_01")
            inside += 1

        assert state.reservation_status == ReservationStatus.CLEARING
        assert inside <= window, (
            f"held the junction for {inside} ticks on a {window}-tick reservation"
        )


class TestTheTilesAreTimedAtThePlanningSpeed:
    """
    plan() ignored the planning speed the caller computed and re-derived tile
    occupancy from state.speed. ScenarioRunner deliberately computes
    `max(state.speed, default_speed_ms)` — with a comment explaining that
    planning at a queued vehicle's crawl inflates how long its body covers each
    tile — and that floor was dead for every mock trajectory.

    The occupancy cap was half-applied too: the body-clearance term was clamped
    but the tile-crossing term was not, so a crawl still produced an unbounded
    reservation.
    """

    @staticmethod
    def planner():
        from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
        from src.state.tile_grid import TileGrid

        return TrajectoryPlanner(TileGrid(10, 10), 0.05)

    @staticmethod
    def state(speed: float):
        from src.state.vehicle_state import VehicleState

        return VehicleState("v", 0.0, 0.0, 0.0, speed=speed, heading=90.0)

    def test_the_given_speed_is_used_rather_than_the_vehicles_own(self):
        planner = self.planner()
        crawling = planner.plan(self.state(0.5), 100, 0, 99, speed=8.0)
        cruising = planner.plan(self.state(8.0), 100, 0, 99, speed=8.0)
        assert crawling == cruising

    def test_omitting_the_speed_still_reads_the_vehicles_own(self):
        planner = self.planner()
        assert planner.plan(self.state(8.0), 100, 0, 99) == planner.plan(
            self.state(8.0), 100, 0, 99, speed=8.0
        )

    @pytest.mark.parametrize("speed", [0.5, 0.05, 0.001])
    def test_a_crawl_cannot_reserve_the_rest_of_the_run(self, speed):
        planner = self.planner()
        trajectory = planner.plan(self.state(speed), 100, 0, 99)
        span = max(p.timestep for p in trajectory) - min(p.timestep for p in trajectory)
        # Ten tiles, each capped at the maximum occupancy, plus the dwell on the
        # last: comfortably inside a 300 s scenario however slow the vehicle is.
        assert span * 0.05 <= 120.0, f"{span} ticks reserved at {speed} m/s"

    def test_the_runners_speed_floor_reaches_the_tiles(self):
        from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
        from src.analytics.mock_driver import MockDriver
        from src.network.factory import IntersectionNetworkFactory
        from src.state.tile_grid import TileGrid

        grid = TileGrid(10, 10)
        driver = MockDriver(IntersectionNetworkFactory.build(), grid,
                            TrajectoryPlanner(grid, 0.05))
        crawling = driver.build_trajectory(
            "v", self.state(0.5), "INT_01", 0.0, 50.0, speed=8.0
        )
        cruising = driver.build_trajectory(
            "v", self.state(8.0), "INT_01", 0.0, 50.0, speed=8.0
        )
        assert len(crawling) == len(cruising)


class TestTheSpeedProfileIsOneEntryPerTick:
    """
    speed_profile was built with one entry per TileTimePair but is consumed one
    entry per tick — VehicleAgent._follow_grant indexes it with ticks since the
    confirmed arrival, and ReservationGrant documents it as 'm/s per simulation
    tick until cleared'. A live trajectory is hundreds of pairs spanning tens of
    ticks, so the two ends read the list on different axes. Invisible only
    because the profile is constant: the first non-flat profile, which is the
    stated purpose of the field, would command the wrong speed for the whole
    crossing.
    """

    @staticmethod
    def trajectory():
        return [
            TileTimePair(tile_id=tile, timestep=tick)
            for tick in range(100, 110)
            for tile in range(5)
        ]

    def test_the_profile_covers_the_ticks_the_trajectory_spans(self):
        from src.protocol.reservation_grant import flat_speed_profile

        assert len(flat_speed_profile(8.0, self.trajectory())) == 10

    def test_a_single_instant_still_gets_one_entry(self):
        from src.protocol.reservation_grant import flat_speed_profile

        assert flat_speed_profile(8.0, [TileTimePair(1, 10)]) == [8.0]

    def test_an_empty_trajectory_still_gets_one_entry(self):
        from src.protocol.reservation_grant import flat_speed_profile

        assert flat_speed_profile(8.0, []) == [8.0]

    @pytest.mark.parametrize("policy_class", [FIFOPolicy, PriorityPolicy])
    def test_both_policies_size_it_by_ticks(self, policy_class):
        grant = policy_class().evaluate(
            request_for("v1", self.trajectory()), ReservationTable(), 0.0
        )
        assert isinstance(grant, ReservationGrant)
        assert len(grant.speed_profile) == 10

    def test_the_signal_sizes_it_by_ticks_too(self):
        from src.analytics.baseline import WebsterBaseline

        signal = WebsterBaseline(spawn_rate=500 / 3600)
        arrival = signal.green_duration / 2
        grant = signal.handle_request(
            request_for("v1", self.trajectory(), arrival_time=arrival), arrival
        )
        assert isinstance(grant, ReservationGrant)
        assert len(grant.speed_profile) == 10

    def test_the_agent_reads_the_last_entry_at_the_end_of_the_window(self):
        """The profile is indexed by ticks, so its last entry is its last tick."""
        from src.agents.vehicle.speed_controller import SpeedController
        from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
        from src.agents.vehicle.vehicle_agent import VehicleAgent
        from src.sim_interface.sim_mock import SimMock
        from src.state.reservation_status import ReservationStatus
        from src.state.tile_grid import TileGrid
        from src.state.vehicle_state import VehicleState

        sim = SimMock()
        sim.connect()
        agent = VehicleAgent("car", sim, TrajectoryPlanner(TileGrid(10, 10), 0.05),
                             SpeedController(sim))
        agent.on_grant(ReservationGrant(
            vehicle_id="car", request_id="r1", confirmed_arrival_time=10.0,
            speed_profile=[4.0, 5.0, 6.0], reserved_tiles=[TileTimePair(1, 200)],
            valid_until=100.0,
        ))
        state = VehicleState("car", 0.0, 0.0, 0.0, speed=8.0, heading=90.0,
                             reservation_status=ReservationStatus.GRANTED,
                             road_id="road_0")
        agent.tick(state, 10.10)             # two ticks after the confirmed time
        assert sim.last_speed_command("car") == 6.0


class TestNestedConfigurationTyposAreCaught:
    """
    _warn_unknown_sections states the rationale — 'a key outside this set is
    almost always a typo, and silently ignoring it is the worst outcome: the run
    uses a default while the author believes their setting took effect' — but it
    iterated only the top level. A typo one level down validated cleanly and the
    study ran on defaults, filing results under settings that were never applied.
    """

    @staticmethod
    def config(data):
        from src.config.simulation_config import SimulationConfig

        return SimulationConfig(data)

    @pytest.mark.parametrize("section,key", [
        ("vehicle", "aproach_distance_m"),
        ("scheduling", "retry_buffer_second"),
        ("tile_grid", "tile_size"),
        ("simulation", "tickrate"),
        ("scenario", "duration_second"),
        ("sumo", "net_fil"),
    ])
    def test_a_mistyped_key_is_rejected(self, section, key):
        from src.config.config_error import ConfigError

        with pytest.raises(ConfigError, match=key):
            self.config({section: {key: 1.0}})

    def test_the_message_suggests_the_key_that_was_meant(self):
        from src.config.config_error import ConfigError

        with pytest.raises(ConfigError, match="approach_distance_m"):
            self.config({"vehicle": {"aproach_distance_m": 60.0}})

    def test_every_key_the_shipped_file_uses_is_accepted(self):
        from src.config.simulation_config import SimulationConfig

        SimulationConfig.load("config/simulation_config.yaml")     # must not raise

    def test_the_densities_mapping_is_still_free_form(self):
        """Its keys are level names, checked by _validate_densities."""
        config = self.config({"scenario": {"densities": {"light": 100}}})
        assert config.density_spawn_rates["light"] == pytest.approx(100 / 3600)


class TestTheDeniedReasonsAreTheOnesThatCanBeGiven:
    """
    DenyReason.MANAGER_FULL and TIMEOUT were never produced anywhere in the
    tree, and nothing enforces the capacity limit MANAGER_FULL names. They read
    as implemented behaviour to anyone extending the policy layer.
    """

    def test_no_reason_exists_that_nothing_can_give(self):
        from src.protocol.deny_reason import DenyReason

        assert {reason.name for reason in DenyReason} == {
            "CONFLICT", "INVALID_REQUEST",
        }


class TestFinishedVehiclesAreReportedThroughTheInterface:
    """
    SumoDriver read `arrived_vehicle_ids` off the simulator with getattr, so any
    ISimInterface implementation that does not happen to define that exact name
    returned [] with no diagnostic — and every arrived vehicle then stayed in
    the agent registry holding tiles for the rest of the run, since
    _despawn_completed_vehicles only removes routes that report completed.
    """

    def test_every_simulator_answers_the_question(self):
        from src.sim_interface.sim_mock import SimMock

        sim = SimMock()
        sim.connect()
        assert sim.arrived_vehicle_ids() == []

    def test_the_driver_asks_the_interface_not_the_object(self):
        from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
        from src.analytics.sumo_driver import SumoDriver
        from src.network.factory import IntersectionNetworkFactory
        from src.sim_interface.sim_mock import SimMock
        from src.state.tile_grid import TileGrid

        sim = SimMock()
        sim.connect()
        grid = TileGrid(10, 10)
        driver = SumoDriver(
            sim=sim, network=IntersectionNetworkFactory.build(),
            tile_grid=grid, planner=TrajectoryPlanner(grid, 0.05),
        )
        sim.arrived_vehicle_ids = lambda: ["gone_1", "gone_2"]
        assert driver.vanished_vehicle_ids() == ["gone_1", "gone_2"]


class TestAMalformedTrafficDatasetIsReportedNotRaised:
    """
    from_csv had no error handling, so a hand-edited CSV raised a raw KeyError
    or ValueError naming neither the file nor the row — exactly the traceback
    the require_file guard two lines above exists to avoid, and one main.py's
    ConfigError handler cannot catch.
    """

    @staticmethod
    def load(tmp_path, text: str):
        from src.state.traffic_volume_config import TrafficVolumeConfig

        csv = tmp_path / "volumes.csv"
        csv.write_text(text)
        return TrafficVolumeConfig.from_csv(csv)

    def test_a_renamed_column_names_the_file(self, tmp_path):
        from src.config.config_error import ConfigError

        with pytest.raises(ConfigError, match="volumes.csv"):
            self.load(tmp_path, "hour,volume\n8,900\n")

    def test_a_renamed_column_names_the_column(self, tmp_path):
        from src.config.config_error import ConfigError

        with pytest.raises(ConfigError, match="vehicles_per_hour"):
            self.load(tmp_path, "hour,volume\n8,900\n")

    def test_a_non_numeric_cell_names_the_row(self, tmp_path):
        from src.config.config_error import ConfigError

        with pytest.raises(ConfigError, match="row 3"):
            self.load(tmp_path, "hour,vehicles_per_hour\n8,900\n9,1;200\n")

    def test_an_impossible_hour_is_reported(self, tmp_path):
        from src.config.config_error import ConfigError

        with pytest.raises(ConfigError, match="row 2"):
            self.load(tmp_path, "hour,vehicles_per_hour\n24,900\n")

    def test_a_well_formed_file_still_loads(self, tmp_path):
        volumes = self.load(tmp_path, "hour,vehicles_per_hour\n8,900\n17,1050\n")
        assert volumes.hours() == [8, 17]


class TestAFailedInsertionDoesNotDiscardTheSweep:
    """
    traci.vehicle.add was the one unwrapped TraCI call in SumoAdapter, so a
    duplicate id after a reset, a missing route, or an unknown vType propagated
    out of check_spawn and through _run to main() — which catches only
    ConfigError around the run block. A 24-run study died mid-sweep with every
    completed scenario discarded, because export_csv comes after the try.
    """

    def test_a_run_survives_a_simulator_that_cannot_insert(self, capsys):
        from src.analytics.scenario_runner import ScenarioRunner
        from src.analytics.traffic_density import TrafficDensity
        from src.network.factory import IntersectionNetworkFactory
        from src.sim_interface.sim_mock import SimMock
        from src.sim_interface.world_state_provider import WorldStateProvider

        sim = SimMock()
        sim.connect()

        def refuse(blueprint_id, spawn_point_index):
            raise RuntimeError("could not insert vehicle: lane occupied")

        sim.spawn_vehicle = refuse
        runner = ScenarioRunner(
            sim=sim, network=IntersectionNetworkFactory.build(),
            world_state_provider=WorldStateProvider(sim),
            scenario_duration_s=30, rng_seed=42,
        )
        metrics = runner.run_scenario(TrafficDensity.HEAVY, "FIFO")

        assert metrics.total_grants == 0
        assert "could not be spawned" in capsys.readouterr().out

    def test_a_healthy_run_reports_no_failures(self, capsys):
        from src.analytics.scenario_runner import make_scenario_runner
        from src.analytics.traffic_density import TrafficDensity
        from src.config.simulation_config import SimulationConfig

        runner = make_scenario_runner(
            SimulationConfig({"scenario": {"duration_seconds": 30}}), use_sumo=False
        )
        runner.run_scenario(TrafficDensity.HEAVY, "FIFO")
        runner.disconnect()
        assert "could not be spawned" not in capsys.readouterr().out


@pytest.mark.skipif(
    importlib.util.find_spec("pygame") is None, reason="pygame not installed"
)
class TestTheVisualiserPanelReportsSeconds:
    """
    The visualiser fed tick indices into DataCollector as if they were seconds,
    so 'Mean wait' was 20x too large — a vehicle refused once waits 20 ticks,
    one simulated second, and the panel printed '20.00s'. The same call mixed
    bases: the request's arrival_time was in seconds while current_time was
    passed as ticks, so the policy's retry window came out one tick wide instead
    of one second.
    """

    @staticmethod
    def visualize():
        import os
        import sys

        os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
        sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
        import visualize

        return visualize

    def test_a_refused_vehicle_reports_its_wait_in_seconds(self):
        visualize = self.visualize()
        sim = visualize.IntersectionSim(density="saturated")
        for _ in range(3000):
            sim.step()

        assert sim.collector.grants, "the run produced no grants to measure"
        # A whole run is far shorter than the tick count would suggest: at
        # 0.05 s a tick, reading ticks as seconds inflates every wait 20-fold.
        assert sim.avg_wait < 3000 * visualize.TICK_DURATION

    def test_the_retry_window_the_policy_returns_is_in_seconds(self):
        visualize = self.visualize()
        sim = visualize.IntersectionSim(density="light")
        for _ in range(600):
            sim.step()

        assert sim.collector.denials or sim.collector.grants
        for event in sim.collector.grants:
            assert event.sim_time <= 600 * visualize.TICK_DURATION


@pytest.mark.skipif(
    importlib.util.find_spec("pygame") is None, reason="pygame not installed"
)
class TestAVisualiserVehicleNeverCrossesOnAnExpiredGrant:
    """
    A GRANTED vehicle held back by the queue ahead — _follow_factor returns 0
    within MIN_FOLLOW_M, and a refused turner shares the lane — could miss its
    reserved window entirely. There was no late-arrival cancel here, unlike
    VehicleAgent._check_late_arrival, so once the tick passed the last reserved
    entry _place_on_schedule returned False and the fallback drove the vehicle
    through at full speed while manager.tick had already expired those tiles and
    could have granted them to somebody else.
    """

    @staticmethod
    def visualize():
        import os
        import sys

        os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
        sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
        import visualize

        return visualize

    def test_a_vehicle_past_its_window_gives_the_reservation_back(self):
        visualize = self.visualize()
        sim = visualize.IntersectionSim(density="light")
        vehicle = sim.vehicles[0] if sim.vehicles else None
        if vehicle is None:
            for _ in range(200):
                sim.step()
                if sim.vehicles:
                    vehicle = sim.vehicles[0]
                    break
        assert vehicle is not None

        sim._send_request(vehicle)
        if vehicle.state != "GRANTED":
            pytest.skip("the first vehicle was refused; nothing to expire")

        # Well clear of the box, with its whole window in the past.
        vehicle.x, vehicle.y = -visualize.APPROACH_M, 0.0
        sim.tick = vehicle.tile_ticks[-1] + 1
        sim._tick_vehicle(vehicle)

        assert vehicle.state != "CLEARING"
        assert vehicle.vid not in sim.manager.active_reservations()

    def test_no_vehicle_is_ever_drawn_crossing_without_one(self):
        visualize = self.visualize()
        sim = visualize.IntersectionSim(density="saturated")
        offences = []
        for _ in range(3000):
            sim.step()
            holders = set(sim.manager.active_reservations())
            for v in sim.vehicles:
                if v.inside_intersection and v.vid not in holders:
                    offences.append((v.vid, sim.tick))
        assert offences == [], (
            f"{len(offences)} vehicle-ticks inside the junction holding nothing, "
            f"first {offences[:3]}"
        )


class TestTheManagerIsAsThreadSafeAsItsTable:
    """
    ReservationTable promises that every mutation is protected by a lock, and
    handle_request honoured that for the table — but the manager's own state,
    the displacement record and the grant and denial counters, sat outside it.
    The guarantee the class appeared to offer was half true.

    The race is not reproducible under CPython's GIL, so these are contract
    tests rather than a reproduction: they pin the invariant a caller is
    entitled to rely on, and would catch an implementation that stopped holding
    it.
    """

    @staticmethod
    def hammer(manager, threads: int = 8, each: int = 400):
        import threading

        def work(worker: int) -> None:
            for index in range(each):
                manager.handle_request(request_for(
                    f"v{worker}_{index}",
                    [TileTimePair(tile_id=index % 20, timestep=9000 + index)],
                ), 0.0)

        runners = [
            threading.Thread(target=work, args=(worker,))
            for worker in range(threads)
        ]
        for runner in runners:
            runner.start()
        for runner in runners:
            runner.join()
        return threads * each

    def test_no_request_goes_uncounted_under_concurrency(self):
        manager = IntersectionManager("INT_01", FIFOPolicy())
        total = self.hammer(manager)
        assert manager.grant_count + manager.deny_count == total

    def test_the_denial_rate_stays_a_proportion(self):
        manager = IntersectionManager("INT_01", FIFOPolicy())
        self.hammer(manager)
        assert 0.0 <= manager.denial_rate <= 1.0

    def test_every_displacement_is_drained_exactly_once(self):
        import threading

        manager = IntersectionManager("INT_01", PriorityPolicy())
        tiles = [TileTimePair(1, 9000)]
        drained: list = []
        stop = threading.Event()

        def drain() -> None:
            while not stop.is_set():
                drained.extend(manager.drain_preemptions())

        reader = threading.Thread(target=drain)
        reader.start()
        try:
            for index in range(300):
                manager.handle_request(request_for(f"normal{index}", tiles), 0.0)
                manager.handle_request(
                    request_for(f"amb{index}", tiles, VehiclePriority.EMERGENCY), 0.0
                )
                # Clear the ambulance so the next round starts on free tiles and
                # produces a displacement of its own.
                manager.on_vehicle_cleared(f"amb{index}")
        finally:
            stop.set()
            reader.join()
        drained.extend(manager.drain_preemptions())

        assert len(drained) == len(set(drained)) == 300


@pytest.mark.skipif(
    importlib.util.find_spec("pygame") is None, reason="pygame not installed"
)
class TestAVisualiserVehicleCanAlwaysAskAgain:
    """
    The expiry branch added for the previous review cleared `grant` and
    `tile_ticks` but left `request_id` set, and the IDLE branch only requests
    `if ... and not v.request_id`. A vehicle whose window lapsed could therefore
    never ask again: it went DENIED, then IDLE, then drove on holding nothing.

    At ten times the shipped demand this produced 78 permanent ghosts and 73,796
    vehicle-ticks inside the junction with no reservation. The invariant test
    written alongside that fix passed only because the shipped demand never
    reaches the branch.
    """

    @staticmethod
    def visualize():
        import os
        import sys

        os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
        sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
        import visualize

        return visualize

    def test_a_vehicle_whose_window_lapsed_requests_again(self):
        visualize = self.visualize()
        sim = visualize.IntersectionSim(density="light")
        vehicle = None
        for _ in range(400):
            sim.step()
            granted = [v for v in sim.vehicles if v.state == "GRANTED"]
            if granted:
                vehicle = granted[0]
                break
        assert vehicle is not None, "no vehicle was ever granted"

        vehicle.x, vehicle.y = -visualize.APPROACH_M * 0.5, 0.0
        sim.tick = vehicle.tile_ticks[-1] + 1
        sim._tick_vehicle(vehicle)
        assert vehicle.state == "DENIED"
        assert not vehicle.request_id, "it still looks like it has a request open"

        vehicle.ticks_since_deny = visualize.DENY_RETRY_TICKS
        sim._tick_vehicle(vehicle)          # DENIED -> IDLE
        sim._tick_vehicle(vehicle)          # IDLE -> asks again
        assert vehicle.state in {"GRANTED", "DENIED"}

    def test_no_vehicle_is_left_unable_to_ask_under_heavy_demand(
        self, monkeypatch
    ):
        """
        At ten times the shipped demand, windows do expire. Every vehicle whose
        window lapses and is still on screen must have asked again — 47 of 47
        never could before this, and none can be left stranded now.

        Deliberately not the broader 'nothing is ever in the box without a
        reservation': at this demand the junction gridlocks and refused vehicles
        are pushed over the line by the queue behind them, which is a queueing
        limit of the demo rather than the defect this guards.
        """
        visualize = self.visualize()
        monkeypatch.setattr(
            visualize, "DENSITY_RATES",
            {k: v * 10 for k, v in visualize.DENSITY_RATES.items()},
        )
        sim = visualize.IntersectionSim(density="saturated")

        expired: set = set()
        asked_again: set = set()
        tick_one = visualize.IntersectionSim._tick_vehicle
        send_one = visualize.IntersectionSim._send_request

        def watched_tick(self, v):
            lapsing = (
                v.state == "GRANTED" and bool(v.tile_ticks)
                and self.tick > v.tile_ticks[-1] and not v.inside_intersection
            )
            result = tick_one(self, v)
            if lapsing and v.state == "DENIED":
                expired.add(v.vid)
            return result

        def watched_send(self, v):
            if v.vid in expired:
                asked_again.add(v.vid)
            return send_one(self, v)

        monkeypatch.setattr(visualize.IntersectionSim, "_tick_vehicle", watched_tick)
        monkeypatch.setattr(visualize.IntersectionSim, "_send_request", watched_send)

        for _ in range(1500):
            sim.step()
        # Long enough for every retry window opened near the end to come round.
        for _ in range(visualize.DENY_RETRY_TICKS * 4):
            sim.step()

        assert expired, "no window ever lapsed, so this proves nothing"

        # The ghost condition exactly: a request id still latched with no grant
        # behind it. The IDLE branch asks only while that id is unset, so a
        # vehicle in this state can never request again for as long as it lives.
        stranded = [
            v.vid for v in sim.vehicles
            if v.request_id and v.grant is None and v.state in {"IDLE", "DENIED"}
        ]
        assert not stranded, (
            f"{len(stranded)} vehicles hold a request id they can never clear: "
            f"{sorted(stranded)[:5]}"
        )


class TestAFailedSpawnDoesNotBecomeARetryStorm:
    """
    check_spawn advanced _next_spawn_time only after the simulator returned, so
    a raising insertion left the timer permanently in the past and the spawner
    retried every tick for the rest of the run. Making the failure survivable —
    the previous review's fix — turned a crash into a busy loop: 20 simulated
    seconds produced 32 attempts, and _config_index, advanced before the call,
    desynchronised the round-robin so surviving arrivals were no longer evenly
    spread over the approaches.
    """

    @staticmethod
    def spawner(sim, rate: float = 0.5):
        from src.analytics.vehicle_spawner import VehicleSpawner

        return VehicleSpawner(spawn_rate=rate, sim=sim, seed=1, start_time=0.0)

    def test_a_refusing_simulator_is_asked_once_per_interval(self):
        from src.sim_interface.sim_mock import SimMock

        sim = SimMock()
        sim.connect()
        attempts = []

        def refuse(blueprint_id, spawn_point_index):
            attempts.append(spawn_point_index)
            raise RuntimeError("lane occupied")

        sim.spawn_vehicle = refuse
        spawner = self.spawner(sim)

        clock = 0.0
        for _ in range(400):                 # 20 simulated seconds at 20 Hz
            try:
                spawner.check_spawn(clock)
            except RuntimeError:
                pass
            clock += 0.05

        assert len(attempts) <= 20, f"{len(attempts)} attempts in 20 seconds"

    def test_the_approach_order_is_not_skewed_by_failures(self):
        from src.sim_interface.sim_mock import SimMock

        sim = SimMock()
        sim.connect()
        calls = {"n": 0}
        seen = []
        original = sim.spawn_vehicle

        def every_other(blueprint_id, spawn_point_index):
            calls["n"] += 1
            if calls["n"] % 2:
                raise RuntimeError("lane occupied")
            seen.append(spawn_point_index)
            return original(blueprint_id, spawn_point_index)

        sim.spawn_vehicle = every_other
        spawner = self.spawner(sim, rate=5.0)

        clock = 0.0
        for _ in range(2000):
            try:
                spawner.check_spawn(clock)
            except RuntimeError:
                pass
            clock += 0.05

        assert len(seen) > 8
        # A refused attempt must not consume an approach: the surviving spawns
        # still walk the eight approaches in order.
        assert seen[:8] == sorted(seen[:8])


class TestAMockCrossingEndsWhenItsReservationDoes:
    """
    _crossing_duration_ticks holds the vehicle for the length of its reservation
    counted from the tick it *enters*, not from the arrival tick the reservation
    was timed for. Entry is gated only on late_arrival_delta >= 0 and lateness is
    tolerated up to late_arrival_threshold_s, so a vehicle entering ten ticks
    late occupies ten ticks past the end of its own window — which the method's
    docstring says cannot happen.
    """

    @staticmethod
    def driver():
        from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
        from src.analytics.mock_driver import MockDriver
        from src.network.factory import IntersectionNetworkFactory
        from src.state.tile_grid import TileGrid

        grid = TileGrid(10, 10)
        return MockDriver(IntersectionNetworkFactory.build(), grid,
                          TrajectoryPlanner(grid, 0.05))

    @pytest.mark.parametrize("late_seconds", [0.0, 0.25, 0.5])
    def test_the_vehicle_is_out_by_the_end_of_its_window(self, late_seconds):
        from src.state.reservation_status import ReservationStatus
        from src.state.vehicle_state import VehicleState

        driver = self.driver()
        state = VehicleState("v", 0.0, 0.0, 0.0, speed=8.0, heading=90.0,
                             reservation_status=ReservationStatus.GRANTED)
        trajectory = driver.build_trajectory("v", state, "INT_01", 0.0, 0.0, 8.0)
        arrival = driver.planner.timestep_at(
            driver.arrival_time(state, 0.0, 0.0, 8.0)
        )
        window = max(pair.timestep for pair in trajectory) - arrival

        # Enters late, as a vehicle held up by traffic ahead legitimately may.
        state.late_arrival_delta = late_seconds
        driver.after_agent_tick("v", state, "INT_01")
        assert state.is_in_junction

        late_ticks = driver.planner.timestep_at(late_seconds)
        inside = 0
        while state.is_in_junction and inside < 500:
            driver.after_agent_tick("v", state, "INT_01")
            inside += 1

        assert inside + late_ticks <= window, (
            f"entered {late_ticks} ticks late, held {inside} more, on a "
            f"{window}-tick reservation"
        )


class TestTheSpeedProfileIsAnchoredWhereItIsRead:
    """
    flat_speed_profile sized and anchored the profile at the trajectory's first
    tick, while VehicleAgent._follow_grant indexes it from confirmed_arrival_time
    — and plan_from_path puts the first tick tolerance_ticks *before* the
    arrival. Under the shipped 0.5 s tolerance that is ten ticks, so profile[0]
    was applied at the arrival instead of ten ticks earlier and the last ten
    entries were unreachable. The mock planner has no leading padding, so the two
    planners disagreed with each other as well.
    """

    def test_the_profile_starts_at_the_confirmed_arrival(self):
        from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
        from src.protocol.reservation_grant import flat_speed_profile
        from src.state.tile_grid import TileGrid

        planner = TrajectoryPlanner(TileGrid(10, 10), 0.05, arrival_tolerance_s=0.5)
        trajectory = planner.plan_from_path(
            path=[(-10.0, 0.0), (10.0, 0.0)], centre_x=0.0, centre_y=0.0,
            arrival_time=10.0, speed=8.0,
        )
        arrival = planner.timestep_at(10.0)
        last = max(pair.timestep for pair in trajectory)

        profile = flat_speed_profile(8.0, trajectory, arrival_timestep=arrival)
        assert len(profile) == last - arrival + 1

    def test_ticks_before_the_arrival_are_not_part_of_the_profile(self):
        from src.protocol.reservation_grant import flat_speed_profile

        trajectory = [TileTimePair(1, tick) for tick in range(90, 111)]
        assert len(flat_speed_profile(8.0, trajectory, arrival_timestep=100)) == 11

    def test_without_an_arrival_it_still_spans_the_trajectory(self):
        from src.protocol.reservation_grant import flat_speed_profile

        trajectory = [TileTimePair(1, tick) for tick in range(100, 110)]
        assert len(flat_speed_profile(8.0, trajectory)) == 10

    def test_the_policies_anchor_it_at_the_arrival_they_confirm(self):
        from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
        from src.state.tile_grid import TileGrid

        planner = TrajectoryPlanner(TileGrid(10, 10), 0.05, arrival_tolerance_s=0.5)
        trajectory = planner.plan_from_path(
            path=[(-10.0, 0.0), (10.0, 0.0)], centre_x=0.0, centre_y=0.0,
            arrival_time=10.0, speed=8.0,
        )
        arrival = planner.timestep_at(10.0)
        request = request_for("v1", trajectory, arrival_time=10.0)
        request.arrival_timestep = arrival
        grant = FIFOPolicy().evaluate(request, ReservationTable(), 0.0)

        last = max(pair.timestep for pair in trajectory)
        assert len(grant.speed_profile) == last - arrival + 1


class TestAnUnreadableTrafficDatasetIsAlwaysReported:
    """
    from_csv caught KeyError and ValueError but csv.DictReader fills a short row
    with None, so int(None) raised TypeError and escaped the ConfigError
    contract. Separately, run_calibrated called peak_hour() — which raises a bare
    ValueError on an empty dataset — before the hours() guard that exists to turn
    exactly this into a one-line report.
    """

    @staticmethod
    def write(tmp_path, text: str):
        csv = tmp_path / "volumes.csv"
        csv.write_text(text)
        return csv

    def test_a_short_row_is_reported_not_raised(self, tmp_path):
        from src.config.config_error import ConfigError
        from src.state.traffic_volume_config import TrafficVolumeConfig

        with pytest.raises(ConfigError, match="row 2"):
            TrafficVolumeConfig.from_csv(
                self.write(tmp_path, "hour,vehicles_per_hour\n7\n")
            )

    def test_an_extra_column_is_reported_not_raised(self, tmp_path):
        from src.config.config_error import ConfigError
        from src.state.traffic_volume_config import TrafficVolumeConfig

        with pytest.raises(ConfigError):
            TrafficVolumeConfig.from_csv(
                self.write(tmp_path, "hour,vehicles_per_hour\n7,100,extra\n")
            )

    def test_an_empty_dataset_is_a_configuration_problem(self, tmp_path):
        from main import build_parser, run_calibrated
        from src.config.config_error import ConfigError
        from src.config.simulation_config import SimulationConfig

        csv = self.write(tmp_path, "hour,vehicles_per_hour\n")
        config = SimulationConfig({"traffic_volume_csv": str(csv)})
        args = build_parser().parse_args(["--peak-hour"])

        with pytest.raises(ConfigError, match="no traffic"):
            run_calibrated(None, None, args, config, "FIFO")


class TestCollisionsAreCountedAsEvents:
    """
    notify_collisions sums the rises of a gauge that reports the number of
    *vehicles* in collision — traci.simulation.getCollidingVehiclesNumber — so
    three separate two-vehicle crashes reported 6 while the docstring written
    alongside it promised 3. The field is named total_collisions, exported under
    that name and summed across repeats, so the study's headline safety figure
    was scaled by the average crash size.
    """

    @staticmethod
    def collector():
        from src.analytics.data_collector import DataCollector

        return DataCollector()

    def test_three_separate_crashes_count_three(self):
        collector = self.collector()
        for count in (0, 2, 0, 2, 0, 2, 0):
            collector.notify_collisions(count)
        assert collector.collisions == 3

    def test_a_crash_persisting_over_several_steps_counts_once(self):
        collector = self.collector()
        for count in (0, 2, 2, 2, 0):
            collector.notify_collisions(count)
        assert collector.collisions == 1

    def test_a_pile_up_that_grows_is_still_one_crash(self):
        collector = self.collector()
        for count in (0, 2, 3, 4, 0):
            collector.notify_collisions(count)
        assert collector.collisions == 1

    def test_a_clean_run_still_reports_none(self):
        collector = self.collector()
        for _ in range(10):
            collector.notify_collisions(0)
        assert collector.collisions == 0


class TestAStopLineCeilingIsNotAPlanningSpeed:
    """
    brake_for_stop_line commands the fastest speed a vehicle can still halt
    from — an upper bound, not a target. SimMock.set_speed writes the commanded
    value straight into state.speed, and _maybe_send_request plans from
    max(state.speed, default_speed_ms), so a queued vehicle planned its crossing
    at 13.71 m/s: 71% above the configured default and above the 8 m/s limit
    every road in the shipped topology declares. Its tiles were then timed for a
    crossing it is not allowed to make — a 37-tick reservation where ~63 is
    right — and the vehicles affected are exactly the retries.
    """

    @staticmethod
    def controller(cruise: float = 8.0):
        from src.agents.vehicle.speed_controller import SpeedController
        from src.sim_interface.sim_mock import SimMock

        sim = SimMock()
        sim.connect()
        return SpeedController(sim, cruise_speed_ms=cruise), sim

    def test_the_stop_line_allowance_never_exceeds_the_cruise_speed(self):
        controller, sim = self.controller()
        controller.brake_for_stop_line("v1", distance_m=50.0)
        assert sim.last_speed_command("v1") == pytest.approx(8.0)

    def test_close_to_the_line_it_still_brakes(self):
        controller, sim = self.controller()
        controller.brake_for_stop_line("v1", distance_m=5.0)
        assert sim.last_speed_command("v1") == pytest.approx((2 * 2.0 * 2.0) ** 0.5)

    def test_a_faster_vehicle_may_still_be_allowed_more(self):
        controller, sim = self.controller(cruise=20.0)
        controller.brake_for_stop_line("v1", distance_m=50.0)
        assert sim.last_speed_command("v1") == pytest.approx((2 * 2.0 * 47.0) ** 0.5)

    def test_no_crossing_in_a_run_is_planned_above_the_configured_speed(self):
        import contextlib
        import io

        from src.analytics.scenario_runner import make_scenario_runner
        from src.analytics.traffic_density import TrafficDensity
        from src.config.simulation_config import SimulationConfig

        runner = make_scenario_runner(
            SimulationConfig({"scenario": {"duration_seconds": 60}}), use_sumo=False
        )
        speeds = []

        def handler(request, current_time):
            speeds.append(request.speed)
            return runner.network.handle_request(request, current_time)

        with contextlib.redirect_stdout(io.StringIO()):
            runner.run_scenario(TrafficDensity.HEAVY, "FIFO", request_handler=handler)
        runner.disconnect()

        assert speeds
        assert max(speeds) == pytest.approx(8.0), (
            f"planned at up to {max(speeds):.2f} m/s on an 8 m/s road"
        )


class TestCommitmentIsRecordedEvenIfTheManagerArrivesLate:
    """
    note_junction_entry latched _was_in_junction before checking
    _target_manager, and returned early on every later tick — so a vehicle that
    reached the junction while no manager was attached could never be marked
    committed. PriorityPolicy then saw it as displaceable, an emergency request
    took its tiles, and on_preempted exempted it from stopping because the latch
    was set: two vehicles in one space, the hazard the rule exists to prevent.
    """

    @staticmethod
    def agent_in_junction():
        from src.agents.vehicle.speed_controller import SpeedController
        from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
        from src.agents.vehicle.vehicle_agent import VehicleAgent
        from src.sim_interface.sim_mock import SimMock
        from src.state.tile_grid import TileGrid
        from src.state.vehicle_state import VehicleState

        sim = SimMock()
        sim.connect()
        agent = VehicleAgent("car", sim, TrajectoryPlanner(TileGrid(10, 10), 0.05),
                             SpeedController(sim))
        state = VehicleState("car", 0.0, 0.0, 0.0, speed=8.0, heading=90.0,
                             road_id=":MOCK_JUNCTION_0_0")
        return agent, state

    def test_a_manager_attached_after_entry_is_still_told(self):
        agent, state = self.agent_in_junction()
        manager = IntersectionManager("INT_01", PriorityPolicy())
        manager.handle_request(request_for("car", [TileTimePair(1, 10)]), 0.0)

        agent.note_junction_entry(state)          # no manager yet
        agent.set_target_manager(manager)
        agent.note_junction_entry(state)          # must catch up

        ambulance = manager.handle_request(
            request_for("amb", [TileTimePair(1, 10)], VehiclePriority.EMERGENCY), 0.1
        )
        assert isinstance(ambulance, ReservationDeny)

    def test_a_manager_present_at_entry_is_told_once(self):
        agent, state = self.agent_in_junction()
        told = []

        class Counting(PriorityPolicy):
            def mark_committed(self, vehicle_id):
                told.append(vehicle_id)
                return super().mark_committed(vehicle_id)

        manager = IntersectionManager("INT_01", Counting())
        agent.set_target_manager(manager)
        agent.note_junction_entry(state)
        agent.note_junction_entry(state)
        agent.note_junction_entry(state)
        assert told == ["car"]

    def test_clearance_is_still_detected_after_a_late_commitment(self):
        from src.state.reservation_status import ReservationStatus

        agent, state = self.agent_in_junction()
        manager = IntersectionManager("INT_01", PriorityPolicy())
        agent.note_junction_entry(state)
        agent.set_target_manager(manager)
        agent.note_junction_entry(state)

        state.road_id = "road_0"
        state.reservation_status = ReservationStatus.CLEARING
        agent.tick(state, 1.0)
        assert state.reservation_status == ReservationStatus.IDLE


class TestTyposInTheNetworkSectionAreCaught:
    """
    The network section was excluded from the per-key typo check, so a mistyped
    'roads' was silently dropped: the topology loaded with its nodes and no
    edges, every route came back empty, every vehicle was despawned on the tick
    it spawned, and the run reported near-zeros. Because a couple of requests
    still got through, the 'no reservation request was sent' diagnostic never
    fired either.
    """

    @staticmethod
    def config(network):
        from src.config.simulation_config import SimulationConfig

        return SimulationConfig({"network": network})

    def test_a_mistyped_roads_key_is_rejected(self):
        from src.config.config_error import ConfigError

        with pytest.raises(ConfigError, match="rods"):
            self.config({
                "intersections": [{"id": "A", "x": 0.0, "y": 0.0}],
                "rods": [],
            })

    def test_a_mistyped_intersection_field_is_rejected(self):
        from src.config.config_error import ConfigError

        with pytest.raises(ConfigError, match="lane_cont"):
            self.config({
                "intersections": [{"id": "A", "x": 0.0, "y": 0.0, "lane_cont": 4}],
                "roads": [],
            })

    def test_a_mistyped_road_field_is_rejected(self):
        from src.config.config_error import ConfigError

        with pytest.raises(ConfigError, match="lenght_m"):
            self.config({
                "intersections": [
                    {"id": "A", "x": 0.0, "y": 0.0}, {"id": "B", "x": 1.0, "y": 0.0},
                ],
                "roads": [{"from": "A", "to": "B", "lenght_m": 100.0}],
            })

    def test_the_shipped_network_is_accepted(self):
        from src.config.simulation_config import SimulationConfig

        SimulationConfig.load("config/simulation_config.yaml")     # must not raise


class TestTheBaselineOccupiesTheJunctionItIsGranted:
    """
    The Webster baseline is wired in as a request_handler that bypasses
    IntersectionManager, so no tiles are ever reserved on a baseline run. In
    SUMO the simulator's own right-of-way still keeps vehicles apart, but
    SimMock.set_simulator_right_of_way only stores a flag — so under `--mock` a
    green phase discharged an unbounded number of vehicles through one junction
    simultaneously while the AIM arm of the same comparison was serialised by
    the reservation table. The two arms were not measuring the same junction.
    """

    @staticmethod
    def signal(network=None):
        from src.analytics.baseline import WebsterBaseline

        return WebsterBaseline(spawn_rate=500 / 3600, network=network)

    def green_arrival(self, signal, bearing: float = 0.0) -> float:
        phase = signal.phase_for_bearing(bearing)
        return phase * signal.green_duration + signal.green_duration / 2

    def test_a_green_grant_reserves_the_space_it_promises(self):
        from src.network.factory import IntersectionNetworkFactory

        network = IntersectionNetworkFactory.build()
        signal = self.signal(network)
        network.register_vehicle_route("v1", -50.0, 0.0, 150.0, 0.0)

        arrival = self.green_arrival(signal)
        result = signal.handle_request(
            request_for("v1", [TileTimePair(1, 10)], arrival_time=arrival), arrival
        )
        assert isinstance(result, ReservationGrant)
        assert network.get_manager("INT_01").active_reservations() == ["v1"]

    def test_two_vehicles_cannot_take_the_same_space_on_one_green(self):
        from src.network.factory import IntersectionNetworkFactory

        network = IntersectionNetworkFactory.build()
        signal = self.signal(network)
        for vehicle_id in ("v1", "v2"):
            network.register_vehicle_route(vehicle_id, -50.0, 0.0, 150.0, 0.0)

        arrival = self.green_arrival(signal)
        tiles = [TileTimePair(1, 10)]
        first = signal.handle_request(
            request_for("v1", tiles, arrival_time=arrival), arrival)
        second = signal.handle_request(
            request_for("v2", tiles, arrival_time=arrival), arrival)

        assert isinstance(first, ReservationGrant)
        assert isinstance(second, ReservationDeny)

    def test_a_red_light_still_refuses_without_consulting_the_table(self):
        from src.network.factory import IntersectionNetworkFactory

        network = IntersectionNetworkFactory.build()
        signal = self.signal(network)
        network.register_vehicle_route("v1", -50.0, 0.0, 150.0, 0.0)

        arrival = self.green_arrival(signal, bearing=0.0)
        result = signal.handle_request(
            request_for("v1", [TileTimePair(1, 10)], arrival_time=arrival), arrival
        )
        assert isinstance(result, ReservationGrant)

        red = signal.handle_request(
            ReservationRequest(
                vehicle_id="v2", length=4.5, width=2.0, arrival_time=arrival,
                speed=8.0, trajectory=[TileTimePair(9, 99)], approach_bearing=180.0,
            ),
            arrival,
        )
        assert isinstance(red, ReservationDeny)

    def test_without_a_network_it_behaves_exactly_as_before(self):
        signal = self.signal()
        arrival = self.green_arrival(signal)
        result = signal.handle_request(
            request_for("v1", [TileTimePair(1, 10)], arrival_time=arrival), arrival
        )
        assert isinstance(result, ReservationGrant)

    def test_a_mock_baseline_run_reserves_tiles(self):
        import contextlib
        import io

        from src.analytics.baseline import WebsterBaseline
        from src.analytics.scenario_runner import make_scenario_runner
        from src.analytics.traffic_density import TrafficDensity
        from src.config.simulation_config import SimulationConfig

        runner = make_scenario_runner(
            SimulationConfig({"scenario": {"duration_seconds": 60}}), use_sumo=False
        )
        signal = WebsterBaseline(
            runner.junction_arrival_rate_for(TrafficDensity.HEAVY),
            network=runner.network,
        )
        occupied = []

        def handler(request, current_time):
            result = signal.handle_request(request, current_time)
            occupied.append(
                sum(len(m.active_reservations()) for m in runner.network.all_managers())
            )
            return result

        with contextlib.redirect_stdout(io.StringIO()):
            runner.run_scenario(
                TrafficDensity.HEAVY, "Webster",
                request_handler=handler, simulator_right_of_way=True,
            )
        runner.disconnect()
        assert max(occupied) > 0, "the baseline never held a tile"


class TestARevisitedEdgeResolvesToTheRightLeg:
    """
    _next_edge_on_route resolved the next edge with route.index(current), which
    returns the *first* occurrence — so a route that revisits an edge picked the
    successor of the earliest traversal. junction_path then returned the turning
    curve for a different crossing, and SumoDriver reserved tiles for a crossing
    the vehicle was not making: through unreserved space, blocking space it
    never enters. Nothing enforces acyclic routes; the shipped routes just
    happen to be simple.
    """

    @staticmethod
    def adapter_with_route(route):
        from src.sim_interface.sumo_adapter import SumoAdapter

        adapter = SumoAdapter.__new__(SumoAdapter)
        adapter._routes = {"v1": tuple(route)}
        adapter._route_position = {}
        return adapter

    def test_a_simple_route_is_unchanged(self):
        adapter = self.adapter_with_route(["a", "b", "c"])
        assert adapter._next_edge_on_route("v1", "a") == "b"
        assert adapter._next_edge_on_route("v1", "b") == "c"
        assert adapter._next_edge_on_route("v1", "c") is None

    def test_a_revisited_edge_advances_rather_than_rewinding(self):
        adapter = self.adapter_with_route(["a", "b", "a", "d"])
        assert adapter._next_edge_on_route("v1", "a") == "b"
        assert adapter._next_edge_on_route("v1", "b") == "a"
        # Second time on 'a' the vehicle is at index 2, not index 0.
        assert adapter._next_edge_on_route("v1", "a") == "d"

    def test_an_edge_not_on_the_route_reports_nothing(self):
        adapter = self.adapter_with_route(["a", "b"])
        assert adapter._next_edge_on_route("v1", "zzz") is None

    def test_position_does_not_carry_between_vehicles(self):
        adapter = self.adapter_with_route(["a", "b", "a", "d"])
        adapter._routes["v2"] = ("a", "b", "a", "d")
        adapter._next_edge_on_route("v1", "a")
        adapter._next_edge_on_route("v1", "b")
        adapter._next_edge_on_route("v1", "a")
        assert adapter._next_edge_on_route("v2", "a") == "b"


class TestAVehicleSumoNeverInsertsIsCleanedUp:
    """
    A vehicle SUMO never manages to insert stayed in _pending_insertion and
    _known for the rest of the scenario, and in the agent registry and route
    table with it: it never reaches the state cache, never completes a route,
    and never appears among the arrived, so nothing removes it. At saturated
    demand — where a departure lane stays occupied, which is exactly when this
    happens — it inflates the active vehicle count for the whole run.
    """

    @staticmethod
    def adapter():
        from src.sim_interface.sumo_adapter import SumoAdapter

        adapter = SumoAdapter.__new__(SumoAdapter)
        adapter._pending_insertion = set()
        adapter._pending_since = {}
        adapter._known = set()
        adapter._step = 0
        return adapter

    def test_a_vehicle_still_waiting_is_not_given_up_on(self):
        adapter = self.adapter()
        adapter._note_pending("veh_1")
        adapter._step = 10
        assert adapter.abandoned_vehicle_ids() == []

    def test_a_vehicle_that_never_departs_is_eventually_abandoned(self):
        from src.sim_interface.sumo_adapter import INSERTION_TIMEOUT_STEPS

        adapter = self.adapter()
        adapter._note_pending("veh_1")
        adapter._step = INSERTION_TIMEOUT_STEPS + 1
        assert adapter.abandoned_vehicle_ids() == ["veh_1"]

    def test_an_abandoned_vehicle_is_reported_once(self):
        from src.sim_interface.sumo_adapter import INSERTION_TIMEOUT_STEPS

        adapter = self.adapter()
        adapter._note_pending("veh_1")
        adapter._step = INSERTION_TIMEOUT_STEPS + 1
        adapter.abandoned_vehicle_ids()
        assert adapter.abandoned_vehicle_ids() == []
        assert "veh_1" not in adapter._known

    def test_every_simulator_answers_the_question(self):
        from src.sim_interface.sim_mock import SimMock

        sim = SimMock()
        sim.connect()
        assert sim.abandoned_vehicle_ids() == []

    def test_the_driver_reports_them_alongside_the_arrived(self):
        from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
        from src.analytics.sumo_driver import SumoDriver
        from src.network.factory import IntersectionNetworkFactory
        from src.sim_interface.sim_mock import SimMock
        from src.state.tile_grid import TileGrid

        sim = SimMock()
        sim.connect()
        grid = TileGrid(10, 10)
        driver = SumoDriver(
            sim=sim, network=IntersectionNetworkFactory.build(),
            tile_grid=grid, planner=TrajectoryPlanner(grid, 0.05),
        )
        sim.arrived_vehicle_ids = lambda: ["arrived_1"]
        sim.abandoned_vehicle_ids = lambda: ["stuck_1"]
        assert sorted(driver.vanished_vehicle_ids()) == ["arrived_1", "stuck_1"]


@pytest.mark.skipif(
    importlib.util.find_spec("matplotlib") is None,
    reason="matplotlib not installed",
)
class TestPlotsLabelTheDemandThatWasRun:
    """
    DENSITY_DEMAND hardcoded 200/500/900/1200 veh/hr for the x-axis labels while
    the demand actually comes from scenario.densities in the YAML. A run
    configured at 1500 veh/hr was plotted as 'Heavy / 900 veh/hr', and the
    figures are what the report cites. The config loader goes to considerable
    lengths to guarantee that the setting honoured is the one the author wrote;
    the plots then quietly relabelled it.
    """

    def test_labels_fall_back_to_the_shipped_demand(self):
        from src.analytics.kpi_plots import _x_labels

        assert _x_labels(["Heavy"], None) == ["Heavy\n900 veh/hr"]

    def test_labels_follow_the_configured_demand(self):
        from src.analytics.kpi_plots import _x_labels

        assert _x_labels(["Heavy"], {"Heavy": 1500.0}) == ["Heavy\n1500 veh/hr"]

    def test_a_scenario_with_no_stated_demand_is_named_alone(self):
        from src.analytics.kpi_plots import _x_labels

        assert _x_labels(["17:00"], {"Heavy": 1500.0}) == ["17:00"]

    def test_the_runner_states_the_demand_it_ran(self):
        from src.analytics.scenario_runner import make_scenario_runner
        from src.config.simulation_config import SimulationConfig

        runner = make_scenario_runner(SimulationConfig({
            "scenario": {"duration_seconds": 5, "densities": {"heavy": 1500}},
        }), use_sumo=False)
        try:
            assert runner.demand_by_scenario()["Heavy"] == pytest.approx(1500.0)
        finally:
            runner.disconnect()
