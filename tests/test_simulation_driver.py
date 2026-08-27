"""
Unit tests for the ISimulationDriver strategies and SpeedController.

SumoDriver is exercised through SimMock rather than a live simulator: it depends
only on ISimInterface, so staging junction geometry on the mock covers its logic
without a SUMO process.
"""
from __future__ import annotations
import math
import pytest

from src.agents.vehicle.speed_controller import SpeedController
from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
from src.analytics.mock_driver import MockDriver
from src.analytics.sumo_driver import SumoDriver
from src.agents.intersection.policies.fifo_policy import FIFOPolicy
from src.network.factory import IntersectionNetworkFactory
from src.sim_interface.sim_mock import SimMock
from src.state.tile_grid import TileGrid
from src.state.reservation_status import ReservationStatus
from src.state.vehicle_state import VehicleState

VEHICLE = "v1"
TICK = 0.05


@pytest.fixture
def sim():
    s = SimMock()
    s.connect()
    return s


@pytest.fixture
def network():
    return IntersectionNetworkFactory.build(policy_factory=FIFOPolicy)


@pytest.fixture
def grid():
    return TileGrid(10, 10, tile_size_m=2.2)


@pytest.fixture
def planner(grid):
    return TrajectoryPlanner(grid, TICK)


@pytest.fixture
def sumo_driver(sim, network, grid, planner):
    return SumoDriver(sim=sim, network=network, tile_grid=grid, planner=planner)


@pytest.fixture
def mock_driver(network, grid, planner):
    return MockDriver(network=network, tile_grid=grid, planner=planner)


def make_state(x=0.0, y=0.0, speed=10.0, status=ReservationStatus.IDLE, road_id="W1_INT_01"):
    return VehicleState(VEHICLE, x=x, y=y, z=0.0, speed=speed, heading=0.0,
                        reservation_status=status, road_id=road_id)


class TestSumoDriverDistance:
    def test_reports_distance_to_the_junction_ahead(self, sumo_driver, sim):
        sim.set_next_junction(VEHICLE, "INT_01", 30.0)
        assert sumo_driver.distance_to_intersection(VEHICLE, make_state(), "INT_01") == 30.0

    def test_none_when_no_junction_is_ahead(self, sumo_driver, sim):
        assert sumo_driver.distance_to_intersection(VEHICLE, make_state(), "INT_01") is None

    def test_none_when_approaching_a_different_junction(self, sumo_driver, sim):
        """
        A vehicle routed to INT_02 but physically approaching INT_01 must not
        reserve tiles at INT_02.
        """
        sim.set_next_junction(VEHICLE, "INT_01", 30.0)
        assert sumo_driver.distance_to_intersection(VEHICLE, make_state(), "INT_02") is None


class TestSumoDriverTrajectory:
    def test_builds_a_trajectory_from_the_staged_path(self, sumo_driver, sim):
        sim.set_junction_path(VEHICLE, [(-11.0, -4.8), (11.0, -4.8)])
        traj = sumo_driver.build_trajectory(
            VEHICLE, make_state(), "INT_01", sim_time=0.0, distance_m=30.0, speed=10.0
        )
        assert traj

    def test_no_path_yields_no_trajectory(self, sumo_driver):
        assert sumo_driver.build_trajectory(
            VEHICLE, make_state(), "INT_01", sim_time=0.0, distance_m=30.0, speed=10.0
        ) == []

    def test_unknown_intersection_yields_no_trajectory(self, sumo_driver, sim):
        sim.set_junction_path(VEHICLE, [(-11.0, -4.8), (11.0, -4.8)])
        assert sumo_driver.build_trajectory(
            VEHICLE, make_state(), "NOT_A_JUNCTION",
            sim_time=0.0, distance_m=30.0, speed=10.0,
        ) == []

    def test_trajectory_and_request_share_one_arrival_prediction(self, sumo_driver, sim):
        """
        The request's arrival_time and the trajectory's timesteps must come from
        the same estimate, or a vehicle reserves one moment and is judged
        against another.
        """
        sim.set_junction_path(VEHICLE, [(-11.0, -4.8), (11.0, -4.8)])
        state = make_state(speed=0.0)
        arrival = sumo_driver.arrival_time(state, sim_time=0.0, distance_m=30.0, speed=10.0)
        traj = sumo_driver.build_trajectory(
            VEHICLE, state, "INT_01", sim_time=0.0, distance_m=30.0, speed=10.0
        )
        earliest_tick = min(p.timestep for p in traj)
        # Reservation opens a tolerance window before the predicted arrival.
        assert earliest_tick <= arrival / TICK


class TestSumoDriverArrivalTime:
    def test_stopped_vehicle_is_predicted_to_arrive_later(self, sumo_driver):
        rolling = sumo_driver.arrival_time(make_state(speed=10.0), 0.0, 50.0, 10.0)
        stopped = sumo_driver.arrival_time(make_state(speed=0.0), 0.0, 50.0, 10.0)
        assert stopped > rolling


class TestSumoDriverJunctionOccupancy:
    def test_granted_vehicle_inside_the_junction_starts_clearing(self, sumo_driver):
        state = make_state(status=ReservationStatus.GRANTED, road_id=":INT_01_13_0")
        sumo_driver.after_agent_tick(VEHICLE, state, "INT_01")
        assert state.reservation_status == ReservationStatus.CLEARING

    def test_granted_vehicle_still_approaching_stays_granted(self, sumo_driver):
        state = make_state(status=ReservationStatus.GRANTED, road_id="W1_INT_01")
        sumo_driver.after_agent_tick(VEHICLE, state, "INT_01")
        assert state.reservation_status == ReservationStatus.GRANTED

    def test_reports_vehicles_the_simulator_removed(self, sumo_driver, sim):
        """SimMock has no arrivals, so the driver must degrade gracefully."""
        assert sumo_driver.vanished_vehicle_ids() == []


class TestMockDriver:
    def test_distance_is_straight_line_to_the_intersection(self, mock_driver):
        # INT_01 sits at the origin in the default ring.
        assert mock_driver.distance_to_intersection(
            VEHICLE, make_state(x=30.0, y=40.0), "INT_01"
        ) == pytest.approx(50.0)

    def test_unknown_intersection_has_no_distance(self, mock_driver):
        assert mock_driver.distance_to_intersection(
            VEHICLE, make_state(), "NOT_A_JUNCTION"
        ) is None

    def test_builds_a_trajectory_without_road_geometry(self, mock_driver):
        traj = mock_driver.build_trajectory(
            VEHICLE, make_state(), "INT_01", sim_time=0.0, distance_m=30.0, speed=10.0
        )
        assert traj

    def test_junction_entry_is_synthesised_with_a_sumo_style_road_id(self, mock_driver):
        """
        The mock writes the same ':'-prefixed road marker SUMO produces, so
        VehicleAgent runs its real clearance logic rather than a test shortcut.
        """
        state = make_state(status=ReservationStatus.GRANTED)
        mock_driver.after_agent_tick(VEHICLE, state, "INT_01")
        assert state.reservation_status == ReservationStatus.CLEARING
        assert state.is_in_junction

    def test_the_vehicle_occupies_the_junction_for_the_time_it_takes_to_cross(
        self, mock_driver
    ):
        """
        Crossing used to take one tick, so a vehicle was in and out roughly
        eighty ticks before the window it had reserved. The table was empty
        whenever anyone asked and no request could ever conflict — a whole run
        of the protocol without a single denial.
        """
        state = make_state(status=ReservationStatus.GRANTED)
        mock_driver.after_agent_tick(VEHICLE, state, "INT_01")   # enters
        assert state.is_in_junction

        ticks = 1
        while state.is_in_junction and ticks < 200:
            mock_driver.after_agent_tick(VEHICLE, state, "INT_01")
            ticks += 1

        assert not state.is_in_junction
        assert ticks > 1, "a crossing that takes one tick reserves nothing"

    def test_a_granted_vehicle_waits_for_its_window(self, mock_driver):
        """The slot has not opened while late_arrival_delta is negative."""
        state = make_state(status=ReservationStatus.GRANTED)
        state.late_arrival_delta = -2.0
        mock_driver.after_agent_tick(VEHICLE, state, "INT_01")
        assert not state.is_in_junction
        assert state.reservation_status == ReservationStatus.GRANTED

    def test_entering_moves_the_vehicle_to_the_intersection(self, mock_driver):
        state = make_state(x=-40.0, y=0.0, status=ReservationStatus.GRANTED)
        mock_driver.after_agent_tick(VEHICLE, state, "INT_01")
        assert (state.x, state.y) == (0.0, 0.0)


class TestSpeedControllerBraking:
    @pytest.fixture
    def controller(self, sim):
        return SpeedController(sim)

    def test_stops_at_the_line(self, controller, sim):
        controller.brake_for_stop_line(VEHICLE, distance_m=3.0)
        assert sim.last_speed_command(VEHICLE) == 0.0

    def test_allowance_follows_the_braking_law(self, controller, sim):
        # v = sqrt(2 * a * s) with a = 2.0 m/s^2 and s = distance - 3m margin.
        controller.brake_for_stop_line(VEHICLE, distance_m=28.0)
        assert sim.last_speed_command(VEHICLE) == pytest.approx(math.sqrt(2 * 2.0 * 25.0))

    def test_allowance_increases_with_distance(self, controller, sim):
        controller.brake_for_stop_line(VEHICLE, distance_m=10.0)
        near = sim.last_speed_command(VEHICLE)
        controller.brake_for_stop_line(VEHICLE, distance_m=50.0)
        assert sim.last_speed_command(VEHICLE) > near

    def test_never_commands_a_negative_speed(self, controller, sim):
        controller.brake_for_stop_line(VEHICLE, distance_m=0.0)
        assert sim.last_speed_command(VEHICLE) == 0.0

    def test_a_stopped_vehicle_is_still_allowed_to_move_off(self, controller, sim):
        """The allowance must not be clamped to the vehicle's current speed."""
        controller.brake_for_stop_line(VEHICLE, distance_m=50.0)
        assert sim.last_speed_command(VEHICLE) > 0.0


class TestSpeedControllerBasics:
    @pytest.fixture
    def controller(self, sim):
        return SpeedController(sim)

    def test_target_speed_is_forwarded(self, controller, sim):
        controller.set_target_speed(VEHICLE, 7.5)
        assert sim.last_speed_command(VEHICLE) == 7.5

    def test_negative_target_is_clamped_to_zero(self, controller, sim):
        controller.set_target_speed(VEHICLE, -5.0)
        assert sim.last_speed_command(VEHICLE) == 0.0

    def test_decelerate_uses_the_observed_speed(self, controller, sim):
        """
        Falling back to the last commanded speed reads zero for a vehicle that
        has been cruising under the simulator's model, braking it to a
        standstill in one tick.
        """
        controller.decelerate(VEHICLE, current_speed=10.0, tick_duration=0.05)
        assert sim.last_speed_command(VEHICLE) == pytest.approx(10.0 - 2.0 * 0.05)

    def test_stop_commands_zero(self, controller, sim):
        controller.stop(VEHICLE)
        assert sim.last_speed_command(VEHICLE) == 0.0
