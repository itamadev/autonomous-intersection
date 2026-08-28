"""
Unit tests for the VehicleAgent finite state machine.

Everything runs against SimMock, so the same FSM transitions a live SUMO run
exercises are covered here without a simulator process.
"""
from __future__ import annotations
import pytest
from src.agents.vehicle.vehicle_agent import VehicleAgent
from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
from src.agents.vehicle.speed_controller import SpeedController
from src.agents.intersection.intersection_manager import IntersectionManager
from src.agents.intersection.policies.fifo_policy import FIFOPolicy
from src.protocol import ReservationGrant, ReservationDeny, DenyReason
from src.sim_interface.sim_mock import SimMock
from src.state.tile_grid import TileGrid
from src.state.tile_time_pair import TileTimePair
from src.state.reservation_status import ReservationStatus
from src.state.vehicle_state import VehicleState


TICK = 0.05
VEHICLE = "v1"

# SUMO names the roads inside a junction with a leading colon.
INSIDE_JUNCTION = ":INT_01_13_0"
OPEN_ROAD = "W1_INT_01"


@pytest.fixture
def sim():
    s = SimMock()
    s.connect()
    return s


@pytest.fixture
def agent(sim):
    planner = TrajectoryPlanner(TileGrid(10, 10), TICK)
    return VehicleAgent(
        vehicle_id=VEHICLE,
        sim=sim,
        planner=planner,
        controller=SpeedController(sim),
        network=None,
    )


@pytest.fixture
def manager():
    return IntersectionManager("INT_01", policy=FIFOPolicy())


def make_state(status=ReservationStatus.IDLE, speed=10.0, road_id=OPEN_ROAD):
    return VehicleState(
        vehicle_id=VEHICLE, x=0.0, y=0.0, z=0.0,
        speed=speed, heading=0.0,
        reservation_status=status, road_id=road_id,
    )


def make_grant(arrival=10.0, profile=None, request_id="req-1"):
    return ReservationGrant(
        vehicle_id=VEHICLE,
        request_id=request_id,
        confirmed_arrival_time=arrival,
        speed_profile=profile if profile is not None else [8.0] * 20,
        reserved_tiles=[TileTimePair(1, 200)],
    )


def make_deny(retry_at=12.0):
    return ReservationDeny(
        vehicle_id=VEHICLE, request_id="req-1",
        reason=DenyReason.CONFLICT, earliest_retry_time=retry_at,
    )


class TestStopLineEnforcement:
    """
    The protocol's safety invariant: only a vehicle holding a grant may enter a
    junction. Without enforcement a vehicle refused close to the line cannot
    shed speed in time and crosses space it never reserved.
    """

    def test_ungranted_vehicle_far_away_may_keep_moving(self, agent, sim):
        sim.set_next_junction(VEHICLE, "INT_01", distance_m=100.0)
        agent.tick(make_state(), sim_time=0.0)
        # The braking law is not a constraint at this range — sqrt(2 * 2.0 * 97)
        # is 19.7 m/s — so the vehicle is allowed its full cruise speed. Not the
        # raw allowance: commanding that would tell it to exceed the road limit.
        assert sim.last_speed_command(VEHICLE) == pytest.approx(8.0)

    def test_ungranted_vehicle_near_the_line_is_slowed(self, agent, sim):
        sim.set_next_junction(VEHICLE, "INT_01", distance_m=10.0)
        agent.tick(make_state(), sim_time=0.0)
        assert sim.last_speed_command(VEHICLE) < 10.0

    def test_ungranted_vehicle_at_the_line_is_stopped(self, agent, sim):
        sim.set_next_junction(VEHICLE, "INT_01", distance_m=3.0)
        agent.tick(make_state(), sim_time=0.0)
        assert sim.last_speed_command(VEHICLE) == 0.0

    def test_allowance_grows_with_distance(self, agent, sim):
        sim.set_next_junction(VEHICLE, "INT_01", distance_m=10.0)
        agent.tick(make_state(), sim_time=0.0)
        near = sim.last_speed_command(VEHICLE)
        sim.set_next_junction(VEHICLE, "INT_01", distance_m=40.0)
        agent.tick(make_state(), sim_time=0.0)
        assert sim.last_speed_command(VEHICLE) > near

    def test_stopped_vehicle_is_not_pinned_at_zero(self, agent, sim):
        """
        Commanding min(current_speed, limit) would ratchet: once a vehicle came
        to rest its own speed would keep re-imposing zero and every queue at a
        red light would deadlock permanently.
        """
        sim.set_next_junction(VEHICLE, "INT_01", distance_m=40.0)
        agent.tick(make_state(speed=0.0), sim_time=0.0)
        assert sim.last_speed_command(VEHICLE) > 0.0

    def test_no_junction_ahead_returns_control_to_the_simulator(self, agent, sim):
        sim.clear_next_junction(VEHICLE)
        agent.tick(make_state(), sim_time=0.0)
        assert sim.speed_control_released(VEHICLE)


class TestFollowGrant:
    def test_follows_the_profile_entry_for_the_current_tick(self, agent, sim):
        agent.on_grant(make_grant(arrival=10.0, profile=[5.0, 6.0, 7.0, 8.0]))
        agent.tick(make_state(ReservationStatus.GRANTED), sim_time=10.12)
        assert sim.last_speed_command(VEHICLE) == 7.0    # 0.12s / 0.05s = index 2

    def test_holds_the_first_entry_before_the_slot_opens(self, agent, sim):
        """
        The vehicle drives at the profile's first speed, which is the speed the
        arrival prediction assumed — it is not held back.

        Holding it was tried: braking invalidates the prediction the grant came
        from, so the vehicle misses the slot it is waiting for, cancels and
        re-requests. Throughput at Heavy density halved. See
        TestVehiclesCannotOutrunTheirOwnPlan for the property that makes the
        missing early-arrival guard safe.
        """
        agent.on_grant(make_grant(arrival=10.0, profile=[5.0, 6.0, 7.0]))
        agent.tick(make_state(ReservationStatus.GRANTED), sim_time=9.0)
        assert sim.last_speed_command(VEHICLE) == 5.0

    def test_the_profile_starts_once_the_vehicle_is_within_tolerance(self, agent, sim):
        """
        The guard uses the same tolerance as the late check, so the two are
        symmetric: inside it the profile runs, outside it the vehicle waits.
        """
        agent.on_grant(make_grant(arrival=10.0, profile=[5.0, 6.0, 7.0]))
        agent.tick(make_state(ReservationStatus.GRANTED), sim_time=9.9)
        assert sim.last_speed_command(VEHICLE) == 5.0

    def test_a_vehicle_already_crossing_is_never_held(self, agent, sim):
        """It cannot stop mid-junction, whatever the clock says."""
        agent.on_grant(make_grant(arrival=10.0, profile=[5.0, 6.0, 7.0]))
        state = make_state(ReservationStatus.GRANTED)
        state.road_id = ":INT_01_0_0"
        agent.tick(state, sim_time=9.0)
        assert sim.last_speed_command(VEHICLE) == 5.0

    def test_holds_the_last_entry_once_the_profile_is_exhausted(self, agent, sim):
        agent.on_grant(make_grant(arrival=10.0, profile=[5.0, 6.0, 7.0]))
        agent.tick(make_state(ReservationStatus.GRANTED), sim_time=99.0)
        assert sim.last_speed_command(VEHICLE) == 7.0

    def test_empty_profile_issues_no_command(self, agent, sim):
        agent.on_grant(make_grant(profile=[]))
        agent.tick(make_state(ReservationStatus.GRANTED), sim_time=10.0)
        assert sim.last_speed_command(VEHICLE) is None


class TestHandleDenial:
    def test_stays_denied_before_the_retry_window(self, agent, sim):
        sim.set_next_junction(VEHICLE, "INT_01", distance_m=30.0)
        agent.on_deny(make_deny(retry_at=12.0))
        state = make_state(ReservationStatus.DENIED)
        agent.tick(state, sim_time=11.0)
        assert state.reservation_status == ReservationStatus.DENIED

    def test_returns_to_idle_at_the_retry_time(self, agent, sim):
        """Returning to IDLE is what re-opens the vehicle for a fresh request."""
        agent.on_deny(make_deny(retry_at=12.0))
        state = make_state(ReservationStatus.DENIED)
        agent.tick(state, sim_time=12.0)
        assert state.reservation_status == ReservationStatus.IDLE

    def test_denied_vehicle_is_held_at_the_stop_line(self, agent, sim):
        sim.set_next_junction(VEHICLE, "INT_01", distance_m=3.0)
        agent.on_deny(make_deny(retry_at=99.0))
        agent.tick(make_state(ReservationStatus.DENIED), sim_time=11.0)
        assert sim.last_speed_command(VEHICLE) == 0.0


class TestCheckCleared:
    def test_entering_the_junction_does_not_yet_clear(self, agent, manager):
        agent._target_manager = manager
        state = make_state(ReservationStatus.CLEARING, road_id=INSIDE_JUNCTION)
        agent.tick(state, sim_time=10.0)
        assert state.reservation_status == ReservationStatus.CLEARING

    def test_leaving_the_junction_clears_and_returns_to_idle(self, agent, manager):
        agent._target_manager = manager
        state = make_state(ReservationStatus.CLEARING, road_id=INSIDE_JUNCTION)
        agent.tick(state, sim_time=10.0)          # inside
        state.road_id = "INT_01_INT_02"
        agent.tick(state, sim_time=10.5)          # back on open road
        assert state.reservation_status == ReservationStatus.IDLE

    def test_clearance_releases_the_vehicles_tiles(self, agent, manager):
        manager._table.reserve(VEHICLE, [TileTimePair(1, 200)])
        agent._target_manager = manager
        state = make_state(ReservationStatus.CLEARING, road_id=INSIDE_JUNCTION)
        agent.tick(state, sim_time=10.0)
        state.road_id = "INT_01_INT_02"
        agent.tick(state, sim_time=10.5)
        assert VEHICLE not in manager.active_reservations()

    def test_does_not_clear_before_ever_entering(self, agent, manager):
        """A granted vehicle still on its approach has not cleared anything."""
        agent._target_manager = manager
        state = make_state(ReservationStatus.CLEARING, road_id=OPEN_ROAD)
        agent.tick(state, sim_time=10.0)
        assert state.reservation_status == ReservationStatus.CLEARING


class TestLateArrival:
    def test_on_time_vehicle_keeps_its_grant(self, agent, manager):
        agent._target_manager = manager
        agent.on_grant(make_grant(arrival=10.0))
        state = make_state(ReservationStatus.GRANTED)
        agent.tick(state, sim_time=10.1)
        assert state.reservation_status == ReservationStatus.GRANTED

    def test_late_vehicle_cancels_and_restarts(self, agent, manager):
        agent._target_manager = manager
        agent.on_grant(make_grant(arrival=10.0))
        state = make_state(ReservationStatus.GRANTED)
        agent.tick(state, sim_time=11.0)         # 1.0s late, threshold is 0.5s
        assert state.reservation_status == ReservationStatus.IDLE

    def test_cancelling_frees_the_tiles_for_others(self, agent, manager):
        manager._table.reserve(VEHICLE, [TileTimePair(1, 200)])
        agent._target_manager = manager
        agent.on_grant(make_grant(arrival=10.0))
        agent.tick(make_state(ReservationStatus.GRANTED), sim_time=11.0)
        assert VEHICLE not in manager.active_reservations()

    def test_vehicle_already_inside_is_not_cancelled(self, agent, manager):
        """Cancelling mid-crossing would abandon a vehicle in the junction."""
        agent._target_manager = manager
        agent.on_grant(make_grant(arrival=10.0))
        state = make_state(ReservationStatus.GRANTED, road_id=INSIDE_JUNCTION)
        agent.tick(state, sim_time=11.0)
        assert state.reservation_status == ReservationStatus.GRANTED

    def test_delta_is_recorded_on_the_state(self, agent, manager):
        agent._target_manager = manager
        agent.on_grant(make_grant(arrival=10.0))
        state = make_state(ReservationStatus.GRANTED)
        agent.tick(state, sim_time=10.2)
        assert state.late_arrival_delta == pytest.approx(0.2)


class TestCancelObserver:
    def test_observer_is_notified_of_cancellations(self, agent, manager):
        seen = []
        agent.set_cancel_observer(seen.append)
        agent.on_grant(make_grant(arrival=10.0))
        agent._target_manager = manager
        agent.tick(make_state(ReservationStatus.GRANTED), sim_time=11.0)
        assert len(seen) == 1
        assert seen[0].vehicle_id == VEHICLE

    def test_cancel_without_a_pending_request_is_a_no_op(self, agent, manager):
        seen = []
        agent.set_cancel_observer(seen.append)
        agent.send_cancel(manager, reason="test")
        assert seen == []


class TestProtocolCallbacks:
    def test_grant_supersedes_a_previous_denial(self, agent):
        agent.on_deny(make_deny())
        agent.on_grant(make_grant())
        assert agent._current_deny is None

    def test_denial_clears_a_previous_grant(self, agent):
        agent.on_grant(make_grant())
        agent.on_deny(make_deny())
        assert agent._current_grant is None
