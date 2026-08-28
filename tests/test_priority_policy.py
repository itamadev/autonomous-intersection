"""
Tests for PriorityPolicy — emergency pre-emption of ordinary reservations.

The safety-critical property here is not that an emergency vehicle gets through;
it is that a vehicle whose reservation was taken away is told. A displaced
vehicle that keeps following its granted speed profile drives into the space just
handed to the vehicle that displaced it.
"""
from __future__ import annotations

import pytest

from src.agents.intersection.intersection_manager import IntersectionManager
from src.agents.intersection.policies.fifo_policy import FIFOPolicy
from src.agents.intersection.policies.priority_policy import PriorityPolicy
from src.agents.vehicle.speed_controller import SpeedController
from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
from src.agents.vehicle.vehicle_agent import VehicleAgent
from src.protocol.reservation_deny import ReservationDeny
from src.protocol.reservation_grant import ReservationGrant
from src.protocol.reservation_request import ReservationRequest
from src.protocol.vehicle_priority import VehiclePriority
from src.sim_interface.sim_mock import SimMock
from src.state.reservation_status import ReservationStatus
from src.state.reservation_table import ReservationTable
from src.state.tile_grid import TileGrid
from src.state.tile_time_pair import TileTimePair
from src.state.vehicle_state import VehicleState

SHARED_SLOT = [TileTimePair(tile_id=1, timestep=100)]


def request(vehicle_id: str, priority=VehiclePriority.NORMAL, tiles=None):
    return ReservationRequest(
        vehicle_id=vehicle_id, length=4.5, width=2.0, arrival_time=10.0,
        speed=8.0, trajectory=tiles if tiles is not None else list(SHARED_SLOT),
        priority=priority,
    )


@pytest.fixture
def policy():
    return PriorityPolicy()


@pytest.fixture
def table():
    return ReservationTable()


def grant_through(policy, table, req):
    """
    Evaluate and apply, as IntersectionManager.handle_request does.

    It mirrors that method rather than calling it, because these tests assert
    against a table they own. TestItMatchesTheManager below pins the mirror to
    the original, so the two cannot quietly drift apart.
    """
    result = policy.evaluate(req, table, current_time=0.0)
    if isinstance(result, ReservationGrant):
        table.reserve_displacing(
            req.vehicle_id, req.trajectory, result.preempted_vehicle_ids
        )
        for displaced in result.preempted_vehicle_ids:
            policy.forget(displaced)
    return result


class TestVehiclePriority:
    def test_emergency_outranks_normal(self):
        assert VehiclePriority.EMERGENCY.outranks(VehiclePriority.NORMAL)

    def test_normal_does_not_outrank_emergency(self):
        assert not VehiclePriority.NORMAL.outranks(VehiclePriority.EMERGENCY)

    def test_a_priority_does_not_outrank_itself(self):
        """Otherwise two peers could displace each other indefinitely."""
        assert not VehiclePriority.EMERGENCY.outranks(VehiclePriority.EMERGENCY)


class TestUncontestedRequests:
    def test_an_empty_junction_grants_ordinary_traffic(self, policy, table):
        assert isinstance(policy.evaluate(request("v1"), table, 0.0), ReservationGrant)

    def test_an_empty_junction_grants_emergency_traffic(self, policy, table):
        result = policy.evaluate(request("amb", VehiclePriority.EMERGENCY), table, 0.0)
        assert isinstance(result, ReservationGrant)

    def test_an_uncontested_grant_displaces_nobody(self, policy, table):
        result = policy.evaluate(request("v1"), table, 0.0)
        assert result.preempted_vehicle_ids == []

    def test_a_free_trajectory_is_granted_even_with_other_traffic_present(
        self, policy, table
    ):
        grant_through(policy, table, request("v1"))
        elsewhere = [TileTimePair(tile_id=99, timestep=100)]
        result = policy.evaluate(request("v2", tiles=elsewhere), table, 0.0)
        assert isinstance(result, ReservationGrant)


class TestOrdinaryTrafficBehavesAsFirstComeFirstServed:
    def test_ordinary_traffic_cannot_displace_anyone(self, policy, table):
        grant_through(policy, table, request("first"))
        assert isinstance(policy.evaluate(request("second"), table, 0.0), ReservationDeny)

    def test_ordinary_traffic_cannot_displace_ordinary_traffic(self, policy, table):
        """Even against a peer, a normal vehicle waits its turn."""
        grant_through(policy, table, request("first"))
        result = policy.evaluate(request("second"), table, 0.0)
        assert isinstance(result, ReservationDeny)

    def test_a_denial_carries_a_retry_window(self, policy, table):
        """Measured from the refusal, so it does not depend on the approach."""
        grant_through(policy, table, request("first"))
        result = policy.evaluate(request("second"), table, 0.0)
        assert result.earliest_retry_time == pytest.approx(1.0)

    def test_the_retry_buffer_is_configurable(self, table):
        short, long_ = PriorityPolicy(0.5), PriorityPolicy(4.0)
        grant_through(short, table, request("first"))
        a = short.evaluate(request("second"), table, 0.0)
        b = long_.evaluate(request("second"), table, 0.0)
        assert b.earliest_retry_time > a.earliest_retry_time

    def test_matches_fifo_when_no_emergency_traffic_exists(self, table):
        """
        Liskov: with ordinary traffic only, every decision must be the one
        FIFOPolicy would have made.
        """
        priority_table, fifo_table = ReservationTable(), ReservationTable()
        priority, fifo = PriorityPolicy(), FIFOPolicy()
        for name in ("a", "b", "c"):
            p = grant_through(priority, priority_table, request(name))
            f = grant_through(fifo, fifo_table, request(name))
            assert type(p) is type(f)


class TestEmergencyPreemption:
    def test_emergency_traffic_displaces_ordinary_traffic(self, policy, table):
        grant_through(policy, table, request("car"))
        result = policy.evaluate(request("amb", VehiclePriority.EMERGENCY), table, 0.0)
        assert isinstance(result, ReservationGrant)

    def test_the_grant_names_who_is_displaced(self, policy, table):
        grant_through(policy, table, request("car"))
        result = policy.evaluate(request("amb", VehiclePriority.EMERGENCY), table, 0.0)
        assert result.preempted_vehicle_ids == ["car"]

    def test_the_policy_does_not_release_anything_itself(self, policy, table):
        """
        Mutating the table from inside evaluate() would break the contract that
        keeps policies interchangeable and desynchronise the manager's records.
        """
        grant_through(policy, table, request("car"))
        policy.evaluate(request("amb", VehiclePriority.EMERGENCY), table, 0.0)
        assert table.owner(SHARED_SLOT[0]) == "car"      # untouched by evaluate

    def test_every_blocker_is_named(self, policy, table):
        grant_through(policy, table, request("car1", tiles=[TileTimePair(1, 100)]))
        grant_through(policy, table, request("car2", tiles=[TileTimePair(2, 100)]))
        crossing = [TileTimePair(1, 100), TileTimePair(2, 100)]
        result = policy.evaluate(
            request("amb", VehiclePriority.EMERGENCY, tiles=crossing), table, 0.0
        )
        assert result.preempted_vehicle_ids == ["car1", "car2"]

    def test_emergency_traffic_does_not_displace_emergency_traffic(self, policy, table):
        """
        Two ambulances trading one slot would leave neither able to cross.
        Ranking them first-come guarantees one proceeds.
        """
        grant_through(policy, table, request("amb1", VehiclePriority.EMERGENCY))
        result = policy.evaluate(request("amb2", VehiclePriority.EMERGENCY), table, 0.0)
        assert isinstance(result, ReservationDeny)

    def test_a_mixed_blocker_set_is_refused(self, policy, table):
        """
        Displacing only the ordinary vehicle would still leave the emergency one
        in the way, so the request buys nothing and is refused whole.
        """
        grant_through(policy, table, request("car", tiles=[TileTimePair(1, 100)]))
        grant_through(policy, table,
                      request("amb1", VehiclePriority.EMERGENCY, tiles=[TileTimePair(2, 100)]))
        crossing = [TileTimePair(1, 100), TileTimePair(2, 100)]
        result = policy.evaluate(
            request("amb2", VehiclePriority.EMERGENCY, tiles=crossing), table, 0.0
        )
        assert isinstance(result, ReservationDeny)

    def test_an_unknown_holder_is_not_displaced(self, policy, table):
        """
        A holder the policy has no record of must not be displaced on an
        assumption. Refusing is recoverable; wrongly displacing a vehicle
        already committed to the junction is not.
        """
        table.reserve("stranger", list(SHARED_SLOT))
        result = policy.evaluate(request("amb", VehiclePriority.EMERGENCY), table, 0.0)
        assert isinstance(result, ReservationDeny)

    def test_a_vehicle_does_not_displace_itself(self, policy, table):
        grant_through(policy, table, request("amb", VehiclePriority.EMERGENCY))
        result = policy.evaluate(request("amb", VehiclePriority.EMERGENCY), table, 0.0)
        assert isinstance(result, ReservationGrant)
        assert result.preempted_vehicle_ids == []


class TestPolicyState:
    def test_reset_forgets_every_remembered_priority(self, policy, table):
        """
        A normal vehicle granted before the reset must not be displaceable
        afterwards: with no record of its claim the policy has to assume the
        stronger one.
        """
        grant_through(policy, table, request("car"))
        policy.reset()
        result = policy.evaluate(request("amb", VehiclePriority.EMERGENCY), table, 0.0)
        assert isinstance(result, ReservationDeny)

    def test_forget_drops_one_vehicle(self, policy, table):
        grant_through(policy, table, request("car"))
        policy.forget("car")
        assert "car" not in policy._granted_priority

    def test_a_displaced_vehicle_is_no_longer_remembered(self, policy, table):
        grant_through(policy, table, request("car"))
        grant_through(policy, table, request("amb", VehiclePriority.EMERGENCY))
        assert "car" not in policy._granted_priority

    def test_non_positive_retry_buffer_is_rejected(self):
        with pytest.raises(ValueError, match="must be positive"):
            PriorityPolicy(retry_buffer_seconds=0)


class TestManagerPerformsThePreemption:
    @pytest.fixture
    def manager(self):
        return IntersectionManager("INT_01", policy=PriorityPolicy())

    def test_the_displaced_vehicle_loses_its_slots(self, manager):
        manager.handle_request(request("car"), 0.0)
        manager.handle_request(request("amb", VehiclePriority.EMERGENCY), 0.0)
        assert "car" not in manager.active_reservations()

    def test_the_emergency_vehicle_holds_them_instead(self, manager):
        manager.handle_request(request("car"), 0.0)
        manager.handle_request(request("amb", VehiclePriority.EMERGENCY), 0.0)
        assert "amb" in manager.active_reservations()

    def test_the_displacement_is_recorded_for_delivery(self, manager):
        manager.handle_request(request("car"), 0.0)
        manager.handle_request(request("amb", VehiclePriority.EMERGENCY), 0.0)
        assert manager.drain_preemptions() == ["car"]

    def test_draining_delivers_each_displacement_once(self, manager):
        manager.handle_request(request("car"), 0.0)
        manager.handle_request(request("amb", VehiclePriority.EMERGENCY), 0.0)
        manager.drain_preemptions()
        assert manager.drain_preemptions() == []

    def test_no_displacement_is_recorded_for_an_ordinary_grant(self, manager):
        manager.handle_request(request("car"), 0.0)
        assert manager.drain_preemptions() == []

    def test_reset_clears_pending_displacements(self, manager):
        manager.handle_request(request("car"), 0.0)
        manager.handle_request(request("amb", VehiclePriority.EMERGENCY), 0.0)
        manager.reset()
        assert manager.drain_preemptions() == []


class TestTheDisplacedVehicleIsTold:
    @pytest.fixture
    def agent(self):
        sim = SimMock()
        sim.connect()
        return VehicleAgent(
            vehicle_id="car", sim=sim,
            planner=TrajectoryPlanner(TileGrid(10, 10), 0.05),
            controller=SpeedController(sim), network=None,
        )

    @staticmethod
    def state(status=ReservationStatus.GRANTED, road_id="W1_INT_01"):
        return VehicleState("car", x=0.0, y=0.0, z=0.0, speed=10.0, heading=90.0,
                            reservation_status=status, road_id=road_id)

    def test_a_displaced_vehicle_gives_up_its_grant(self, agent):
        agent.on_grant(ReservationGrant(
            vehicle_id="car", request_id="r1", confirmed_arrival_time=10.0,
            speed_profile=[8.0], reserved_tiles=list(SHARED_SLOT),
        ))
        agent.on_preempted(self.state())
        assert agent._current_grant is None

    def test_a_displaced_vehicle_returns_to_idle(self, agent):
        state = self.state()
        agent.on_preempted(state)
        assert state.reservation_status == ReservationStatus.IDLE

    def test_a_vehicle_inside_the_junction_is_left_alone(self, agent):
        """
        It cannot stop there, and the space it occupies had to be clear of the
        emergency vehicle's trajectory for that grant to be issued. Braking
        mid-junction would create the obstruction the hand-over avoids.
        """
        state = self.state(road_id=":INT_01_13_0")
        agent.on_preempted(state)
        assert state.reservation_status == ReservationStatus.GRANTED


class TestSubstitutableInAFullRun:
    """
    Liskov at the level that matters: swapping the policy must not change a run
    that contains no emergency traffic. If it did, no result measured under one
    policy could be compared with a result measured under the other.
    """

    @staticmethod
    def run_with(policy: str, emergency_share: float = 0.0):
        from src.analytics.scenario_runner import make_scenario_runner
        from src.analytics.traffic_density import TrafficDensity
        from src.config.simulation_config import SimulationConfig

        config = SimulationConfig({
            "scheduling": {"policy": policy},
            "vehicle": {"emergency_share": emergency_share},
            "scenario": {"duration_seconds": 20},
        })
        runner = make_scenario_runner(config)
        return runner.run_scenario(TrafficDensity.SATURATED, policy)

    def test_identical_to_fifo_without_emergency_traffic(self):
        fifo = self.run_with("fifo")
        priority = self.run_with("priority")
        assert (fifo.total_grants, fifo.total_denials) == (
            priority.total_grants, priority.total_denials
        )

    def test_wait_times_match_without_emergency_traffic(self):
        assert self.run_with("fifo").mean_wait_time == pytest.approx(
            self.run_with("priority").mean_wait_time
        )

    def test_emergency_traffic_changes_the_outcome(self):
        """Otherwise the priority path is not actually doing anything."""
        without = self.run_with("priority", emergency_share=0.0)
        with_emergency = self.run_with("priority", emergency_share=0.5)
        assert (without.total_grants, without.total_denials) != (
            with_emergency.total_grants, with_emergency.total_denials
        )

    def test_no_collisions_when_pre_emption_is_active(self):
        """
        The displaced vehicle must actually be told. One that kept following its
        granted profile would drive into the space just handed away.
        """
        assert self.run_with("priority", emergency_share=0.5).total_collisions == 0


class TestItMatchesTheManager:
    """
    grant_through() above mirrors IntersectionManager.handle_request. A mirror
    that drifts is worse than none: the tests would keep passing while
    describing behaviour the real manager no longer has. These run the same
    exchanges through the manager itself and check the outcomes agree.
    """

    @staticmethod
    def _through_manager(requests):
        manager = IntersectionManager("INT_TEST", PriorityPolicy())
        results = [manager.handle_request(req, 0.0) for req in requests]
        return manager, results

    def test_displacement_agrees(self):
        exchange = [request("car"), request("amb", VehiclePriority.EMERGENCY)]

        policy, table = PriorityPolicy(), ReservationTable()
        mirrored = [grant_through(policy, table, req) for req in exchange]
        manager, direct = self._through_manager(exchange)

        assert [type(r) for r in mirrored] == [type(r) for r in direct]
        assert direct[1].preempted_vehicle_ids == mirrored[1].preempted_vehicle_ids
        assert table.vehicles() == manager.active_reservations() == ["amb"]

    def test_the_displaced_vehicle_is_forgotten_by_both(self):
        exchange = [request("car"), request("amb", VehiclePriority.EMERGENCY)]

        policy, table = PriorityPolicy(), ReservationTable()
        for req in exchange:
            grant_through(policy, table, req)
        manager, _ = self._through_manager(exchange)

        assert "car" not in policy._granted_priority
        assert "car" not in manager._policy._granted_priority

    def test_a_committed_vehicle_is_refused_by_both(self):
        policy, table = PriorityPolicy(), ReservationTable()
        grant_through(policy, table, request("car"))
        policy.mark_committed("car")
        mirrored = grant_through(
            policy, table, request("amb", VehiclePriority.EMERGENCY)
        )

        manager = IntersectionManager("INT_TEST", PriorityPolicy())
        manager.handle_request(request("car"), 0.0)
        manager.mark_committed("car")
        direct = manager.handle_request(
            request("amb", VehiclePriority.EMERGENCY), 0.0
        )

        assert isinstance(mirrored, ReservationDeny)
        assert isinstance(direct, ReservationDeny)


class TestAFailedReservationChangesNothing:
    """
    Displacement and reservation must succeed or fail together. Freeing the
    displaced vehicles' tiles has to come first — they are the tiles being taken
    over — so a failure in between used to leave them stripped of reservations
    in favour of a grant that was never issued: they would drive on holding
    nothing while the requester was denied.
    """

    @staticmethod
    def _reserve_that_fails(table, holder, tiles):
        """Wedge a slot in so reserve() raises after the release has happened."""
        original = table.reserve

        def failing(vehicle_id, trajectory):
            if vehicle_id == holder:
                raise RuntimeError("slot taken between evaluate and reserve")
            return original(vehicle_id, trajectory)

        table.reserve = failing

    def test_the_displaced_vehicle_keeps_its_tiles(self):
        policy, table = PriorityPolicy(), ReservationTable()
        grant_through(policy, table, request("car"))
        held_before = set(table.vehicles())

        self._reserve_that_fails(table, "amb", SHARED_SLOT)
        with pytest.raises(RuntimeError):
            table.reserve_displacing("amb", SHARED_SLOT, ["car"])

        assert set(table.vehicles()) == held_before == {"car"}
        assert table.owner(SHARED_SLOT[0]) == "car"

    def test_the_manager_denies_and_leaves_the_holder_alone(self):
        manager = IntersectionManager("INT_TEST", PriorityPolicy())
        manager.handle_request(request("car"), 0.0)

        self._reserve_that_fails(manager._table, "amb", SHARED_SLOT)
        result = manager.handle_request(
            request("amb", VehiclePriority.EMERGENCY), 0.0
        )

        assert isinstance(result, ReservationDeny)
        assert manager.active_reservations() == ["car"]
        assert manager.drain_preemptions() == [], (
            "nobody was displaced, so nobody should be told they were"
        )

    def test_the_denied_requester_is_not_remembered_as_a_holder(self):
        """
        The policy records a grant while proposing it. If the reservation then
        fails, that record has to go, or the requester is judged on a claim it
        never had.
        """
        manager = IntersectionManager("INT_TEST", PriorityPolicy())
        manager.handle_request(request("car"), 0.0)

        self._reserve_that_fails(manager._table, "amb", SHARED_SLOT)
        manager.handle_request(request("amb", VehiclePriority.EMERGENCY), 0.0)

        assert "amb" not in manager._policy._granted_priority

    def test_the_displaced_vehicle_keeps_its_recorded_priority(self):
        """
        Its claim must survive too. Forgotten, the next request would judge it
        by the unknown-holder rule rather than by what it was granted.
        """
        policy, table = PriorityPolicy(), ReservationTable()
        grant_through(policy, table, request("car"))

        self._reserve_that_fails(table, "amb", SHARED_SLOT)
        with pytest.raises(RuntimeError):
            table.reserve_displacing("amb", SHARED_SLOT, ["car"])

        assert policy._granted_priority["car"] is VehiclePriority.NORMAL
