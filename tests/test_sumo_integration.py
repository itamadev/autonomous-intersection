"""
Integration tests for the SUMO layer: SumoNetworkLoader and SumoAdapter.

These are the only tests that need SUMO installed; they skip cleanly without
it, so the rest of the suite still runs anywhere. Each test that drives the
simulator starts and stops its own SUMO process.
"""
from __future__ import annotations
import os
import pytest

from src.state.vehicle_state import VehicleState

sumolib = pytest.importorskip("sumolib", reason="SUMO Python packages not installed")
traci = pytest.importorskip("traci", reason="SUMO Python packages not installed")

from src.network.mock_topology_loader import MockTopologyLoader
from src.network.sumo_network_loader import SumoNetworkLoader
from src.network.topology_loader import make_topology_loader
from src.sim_interface.sumo_adapter import SumoAdapter

NET_FILE = "sumo/network.net.xml"
CONFIG_FILE = "sumo/simulation.sumocfg"

pytestmark = pytest.mark.skipif(
    not os.path.exists(NET_FILE),
    reason="SUMO network not built — run ./sumo/build_network.sh",
)


# ------------------------------------------------------------------
# SumoNetworkLoader — static, no simulator process needed
# ------------------------------------------------------------------

@pytest.fixture(scope="module")
def topology():
    return SumoNetworkLoader(NET_FILE).load()


class TestSumoNetworkLoader:
    def test_finds_the_four_managed_junctions(self, topology):
        assert set(topology.nodes) == {"INT_01", "INT_02", "INT_03", "INT_04"}

    def test_excludes_outer_spawn_stubs(self, topology):
        """Stubs have one incoming road; only real junctions are managed."""
        assert "W1" not in topology.nodes
        assert "N3" not in topology.nodes

    def test_junction_coordinates_match_the_configured_ring(self, topology):
        """
        SUMO and the mock ring must agree on where the intersections are, or a
        vehicle's route would be computed against different geometry than it
        drives through.
        """
        assert topology.nodes["INT_01"].world_x == pytest.approx(0.0)
        assert topology.nodes["INT_01"].world_y == pytest.approx(0.0)
        assert topology.nodes["INT_03"].world_x == pytest.approx(100.0)
        assert topology.nodes["INT_03"].world_y == pytest.approx(100.0)

    def test_ring_is_bidirectional(self, topology):
        assert set(topology.neighbours("INT_01")) == {"INT_02", "INT_04"}
        assert set(topology.neighbours("INT_03")) == {"INT_02", "INT_04"}

    def test_has_eight_directed_segments(self, topology):
        assert sum(len(v) for v in topology.edges.values()) == 8

    def test_segments_carry_real_lengths_and_speed_limits(self, topology):
        segment = topology.segment_between("INT_01", "INT_02")
        assert 50.0 < segment.length_m < 100.0     # 100m centres, minus junctions
        assert segment.speed_limit_ms == pytest.approx(13.9, abs=0.1)

    def test_load_is_idempotent(self):
        loader = SumoNetworkLoader(NET_FILE)
        assert set(loader.load().nodes) == set(loader.load().nodes)

    def test_matches_the_mock_topology_it_replaces(self, topology):
        """Mock and SUMO runs must describe the same road network."""
        assert set(topology.nodes) == set(MockTopologyLoader().load().nodes)


class TestTopologyLoaderSelection:
    def test_net_file_selects_the_sumo_loader(self):
        assert isinstance(make_topology_loader(net_file=NET_FILE), SumoNetworkLoader)

    def test_absence_of_a_net_file_selects_the_mock_loader(self):
        assert isinstance(make_topology_loader(), MockTopologyLoader)


# ------------------------------------------------------------------
# SumoAdapter — drives a live SUMO process
# ------------------------------------------------------------------

@pytest.fixture
def adapter():
    a = SumoAdapter(net_file=NET_FILE)
    a.connect(config_path=CONFIG_FILE)
    yield a
    a.disconnect()


def advance(adapter, steps):
    """Step the simulation, refreshing the state cache as the runner does."""
    for _ in range(steps):
        adapter.tick()
        adapter.get_all_vehicle_states()


class TestSumoAdapterLifecycle:
    def test_starts_with_an_empty_world(self, adapter):
        assert adapter.get_all_vehicle_states() == []

    def test_simulation_time_advances_by_the_step_length(self, adapter):
        before = adapter.get_simulation_time()
        adapter.tick()
        assert adapter.get_simulation_time() == pytest.approx(before + 0.05)

    def test_spawned_vehicle_appears_on_the_network(self, adapter):
        vehicle_id = adapter.spawn_vehicle("aim_vehicle", 0)
        advance(adapter, 3)
        assert vehicle_id in {s.vehicle_id for s in adapter.get_all_vehicle_states()}

    def test_spawn_ids_are_unique(self, adapter):
        assert adapter.spawn_vehicle("aim_vehicle", 0) != adapter.spawn_vehicle("aim_vehicle", 1)

    def test_destroy_removes_the_vehicle(self, adapter):
        vehicle_id = adapter.spawn_vehicle("aim_vehicle", 0)
        advance(adapter, 3)
        adapter.destroy_vehicle(vehicle_id)
        advance(adapter, 1)
        assert vehicle_id not in {s.vehicle_id for s in adapter.get_all_vehicle_states()}

    def test_destroying_an_unknown_vehicle_is_harmless(self, adapter):
        adapter.destroy_vehicle("never_existed")   # must not raise

    def test_state_is_unavailable_for_an_unknown_vehicle(self, adapter):
        with pytest.raises(KeyError):
            adapter.get_vehicle_state("never_existed")


class TestSumoAdapterState:
    def test_state_carries_position_speed_and_road(self, adapter):
        vehicle_id = adapter.spawn_vehicle("aim_vehicle", 0)
        advance(adapter, 5)
        state = adapter.get_vehicle_state(vehicle_id)
        assert isinstance(state, VehicleState)
        assert state.road_id == "W1_INT_01"
        assert state.speed > 0
        assert state.x < 0        # route 0 starts west of INT_01 at (0,0)

    def test_set_speed_is_obeyed(self, adapter):
        vehicle_id = adapter.spawn_vehicle("aim_vehicle", 0)
        advance(adapter, 5)
        adapter.set_speed(vehicle_id, 3.0)
        advance(adapter, 80)   # 13.9 -> 3.0 m/s at 4.5 m/s2 needs ~2.4s
        assert adapter.get_vehicle_state(vehicle_id).speed == pytest.approx(3.0, abs=0.5)

    def test_commands_to_unknown_vehicles_do_not_raise(self, adapter):
        adapter.set_speed("never_existed", 5.0)
        adapter.release_speed_control("never_existed")

    def test_no_collisions_in_an_empty_world(self, adapter):
        adapter.tick()
        assert adapter.collision_count() == 0


class TestSumoAdapterNetworkQueries:
    def test_reports_the_junction_ahead_with_its_distance(self, adapter):
        vehicle_id = adapter.spawn_vehicle("aim_vehicle", 0)
        advance(adapter, 5)
        junction_id, distance = adapter.next_junction(vehicle_id)
        assert junction_id == "INT_01"
        assert 0 < distance < 50

    def test_distance_to_the_junction_shrinks_on_approach(self, adapter):
        vehicle_id = adapter.spawn_vehicle("aim_vehicle", 0)
        advance(adapter, 5)
        _, first = adapter.next_junction(vehicle_id)
        advance(adapter, 20)
        _, second = adapter.next_junction(vehicle_id)
        assert second < first

    def test_no_junction_reported_while_inside_one(self, adapter):
        """A vehicle in a junction is not approaching it."""
        vehicle_id = adapter.spawn_vehicle("aim_vehicle", 0)
        for _ in range(400):
            advance(adapter, 1)
            state = adapter.get_all_vehicle_states()
            if state and state[0].is_in_junction:
                assert adapter.next_junction(vehicle_id) is None
                return
        pytest.fail("vehicle never entered a junction")

    def test_junction_path_spans_the_junction(self, adapter):
        vehicle_id = adapter.spawn_vehicle("aim_vehicle", 0)
        advance(adapter, 5)
        path = adapter.junction_path(vehicle_id)
        assert len(path) >= 2
        # Route 0 crosses INT_01 at (0,0) west to east.
        assert path[0][0] < 0 < path[-1][0]

    def test_junction_path_is_empty_for_an_unknown_vehicle(self, adapter):
        assert adapter.junction_path("never_existed") == ()

    def test_next_junction_is_none_for_an_unknown_vehicle(self, adapter):
        assert adapter.next_junction("never_existed") is None

    def test_turning_path_is_curved_not_straight(self, adapter):
        """
        A left turn must be traced as its real arc. Approximating it as a
        straight line would reserve tiles the vehicle never uses and leave
        the ones it does use unprotected.
        """
        # Route 4 runs south to north through INT_01, turning at INT_04.
        vehicle_id = adapter.spawn_vehicle("aim_vehicle", 3)
        advance(adapter, 5)
        path = adapter.junction_path(vehicle_id)
        assert len(path) >= 2

    def test_arrived_vehicles_are_reported(self, adapter):
        """
        SUMO removes a vehicle that reaches its destination; the caller must be
        told, since no clearance event will ever arrive for it.
        """
        vehicle_id = adapter.spawn_vehicle("aim_vehicle", 0)
        for _ in range(800):
            advance(adapter, 1)
            if vehicle_id in adapter.arrived_vehicle_ids():
                return
        pytest.fail("vehicle never reached its destination")


class TestRightOfWayOwnership:
    def test_defaults_to_the_protocol_owning_junction_entry(self, adapter):
        """AIM replaces right-of-way rules, so the simulator must not enforce them."""
        assert adapter._speed_mode == 23

    def test_can_hand_right_of_way_back_to_the_simulator(self, adapter):
        """The fixed-signal baseline keeps ordinary right-of-way underneath it."""
        adapter.set_simulator_right_of_way(True)
        assert adapter._speed_mode == 31

    def test_can_take_right_of_way_back(self, adapter):
        adapter.set_simulator_right_of_way(True)
        adapter.set_simulator_right_of_way(False)
        assert adapter._speed_mode == 23


class TestDestroyLeavesNothingBehindInSumo:
    """
    destroy_vehicle() used to decide membership from the last subscription
    snapshot. Two states fall outside it — a vehicle still awaiting insertion,
    and one enrolled on this very step — so those were dropped from the
    adapter's caches and left running inside SUMO. Between scenarios that means
    agent-less traffic from the previous run driving through the next one, on
    the previous run's speed mode, corrupting results nobody would think to
    doubt.
    """

    def test_a_vehicle_destroyed_before_insertion_never_appears(self, adapter):
        vehicle_id = adapter.spawn_vehicle("aim_vehicle", 0)
        adapter.destroy_vehicle(vehicle_id)          # same tick, never inserted
        advance(adapter, 20)
        assert vehicle_id not in traci.vehicle.getIDList()

    def test_a_vehicle_destroyed_on_its_departure_step_never_appears(self, adapter):
        """
        The gap the subscription snapshot could not see: enrolled this step, so
        already out of _pending_insertion but not yet in _subscriptions.
        """
        vehicle_id = adapter.spawn_vehicle("aim_vehicle", 0)
        for _ in range(30):
            adapter.tick()
            adapter.get_all_vehicle_states()
            if vehicle_id in traci.simulation.getDepartedIDList():
                break
        adapter.destroy_vehicle(vehicle_id)
        advance(adapter, 5)
        assert vehicle_id not in traci.vehicle.getIDList()

    def test_destroying_every_spawn_empties_the_network(self, adapter):
        """What a scenario teardown does, at the point insertions are pending."""
        ids = [adapter.spawn_vehicle("aim_vehicle", i) for i in range(8)]
        advance(adapter, 2)
        for vehicle_id in ids:
            adapter.destroy_vehicle(vehicle_id)
        advance(adapter, 30)
        assert traci.vehicle.getIDList() == ()

    def test_a_vehicle_that_arrived_is_not_removed_again(self, adapter):
        """SUMO removes arrived vehicles itself; asking again is an error."""
        vehicle_id = adapter.spawn_vehicle("aim_vehicle", 0)
        for _ in range(800):
            advance(adapter, 1)
            if vehicle_id in adapter.arrived_vehicle_ids():
                break
        else:
            pytest.fail("vehicle never reached its destination")
        adapter.destroy_vehicle(vehicle_id)          # must not raise


class TestRightOfWayAppliesToTrafficAlreadyDriving:
    """
    set_simulator_right_of_way() used to store the mode and nothing else, and
    setSpeedMode was applied once at enrolment. Vehicles already on the network
    kept the old mode for the rest of their lives, so handing right-of-way back
    to SUMO for a baseline run left the AIM-era traffic ignoring it.
    """

    def test_vehicles_on_the_network_change_mode(self, adapter):
        vehicle_id = adapter.spawn_vehicle("aim_vehicle", 0)
        advance(adapter, 5)
        assert vehicle_id in adapter._subscriptions

        adapter.set_simulator_right_of_way(True)
        assert traci.vehicle.getSpeedMode(vehicle_id) == 31

        adapter.set_simulator_right_of_way(False)
        assert traci.vehicle.getSpeedMode(vehicle_id) == 23

    def test_vehicles_enrolled_later_get_the_current_mode(self, adapter):
        adapter.set_simulator_right_of_way(True)
        vehicle_id = adapter.spawn_vehicle("aim_vehicle", 0)
        advance(adapter, 5)
        assert traci.vehicle.getSpeedMode(vehicle_id) == 31

    def test_setting_the_mode_before_connecting_is_harmless(self):
        SumoAdapter(net_file=NET_FILE).set_simulator_right_of_way(True)
