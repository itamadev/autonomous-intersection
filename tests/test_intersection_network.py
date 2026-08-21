"""
Unit tests for IntersectionNetwork, IntersectionRouter, NetworkTopology.
All tests use MockTopologyLoader — zero simulator dependency.
"""
from __future__ import annotations
import pytest
from src.network.intersection_node import IntersectionNode
from src.network.road_segment import RoadSegment
from src.network.topology import NetworkTopology
from src.network.router import IntersectionRouter
from src.network.intersection_network import IntersectionNetwork
from src.network.factory import IntersectionNetworkFactory
from src.network.mock_topology_loader import MockTopologyLoader
from src.agents.intersection.intersection_manager import IntersectionManager
from src.agents.intersection.policies.fifo_policy import FIFOPolicy
from src.protocol import ReservationRequest, ReservationGrant, ReservationDeny
from src.state.tile_time_pair import TileTimePair


# ─────────────────────────────────────────────
# Fixtures
# ─────────────────────────────────────────────

@pytest.fixture
def linear_topology():
    """INT_01 → INT_02 → INT_03 (directed chain, 50m segments)."""
    topology = NetworkTopology()
    topology.add_node(IntersectionNode("INT_01", 0.0, 0.0))
    topology.add_node(IntersectionNode("INT_02", 50.0, 0.0))
    topology.add_node(IntersectionNode("INT_03", 100.0, 0.0))
    topology.add_edge(RoadSegment("INT_01", "INT_02", 50.0))
    topology.add_edge(RoadSegment("INT_02", "INT_03", 50.0))
    return topology


@pytest.fixture
def linear_network(linear_topology):
    """IntersectionNetwork built from a directed 3-node chain."""
    router = IntersectionRouter(linear_topology)
    managers = {
        iid: IntersectionManager(intersection_id=iid, policy=FIFOPolicy())
        for iid in linear_topology.nodes
    }
    return IntersectionNetwork(linear_topology, managers, router)


@pytest.fixture
def ring_network():
    """Default 4-intersection bidirectional ring via factory."""
    return IntersectionNetworkFactory.build()


# ─────────────────────────────────────────────
# NetworkTopology tests
# ─────────────────────────────────────────────

class TestNetworkTopology:
    def test_add_node_and_query(self, linear_topology):
        assert "INT_01" in linear_topology.nodes
        assert len(linear_topology) == 3

    def test_neighbours_returns_reachable(self, linear_topology):
        assert linear_topology.neighbours("INT_01") == ["INT_02"]

    def test_leaf_node_has_no_neighbours(self, linear_topology):
        assert linear_topology.neighbours("INT_03") == []

    def test_segment_between_known(self, linear_topology):
        seg = linear_topology.segment_between("INT_01", "INT_02")
        assert seg is not None
        assert seg.length_m == 50.0

    def test_segment_between_unknown_returns_none(self, linear_topology):
        assert linear_topology.segment_between("INT_03", "INT_01") is None

    def test_add_edge_unknown_node_raises(self, linear_topology):
        with pytest.raises(KeyError):
            linear_topology.add_edge(RoadSegment("INT_01", "INT_GHOST", 10.0))

    def test_repr_contains_counts(self, linear_topology):
        r = repr(linear_topology)
        assert "nodes=3" in r
        assert "edges=2" in r


# ─────────────────────────────────────────────
# IntersectionRouter tests
# ─────────────────────────────────────────────

class TestIntersectionRouter:
    def test_direct_path(self, linear_topology):
        router = IntersectionRouter(linear_topology)
        assert router.route("INT_01", "INT_03") == ["INT_01", "INT_02", "INT_03"]

    def test_single_hop_path(self, linear_topology):
        router = IntersectionRouter(linear_topology)
        assert router.route("INT_01", "INT_02") == ["INT_01", "INT_02"]

    def test_same_origin_destination(self, linear_topology):
        router = IntersectionRouter(linear_topology)
        assert router.route("INT_01", "INT_01") == ["INT_01"]

    def test_no_path_returns_empty(self, linear_topology):
        # INT_03 has no outbound edges → no path back to INT_01
        router = IntersectionRouter(linear_topology)
        assert router.route("INT_03", "INT_01") == []

    def test_nearest_intersection(self, linear_topology):
        router = IntersectionRouter(linear_topology)
        assert router.nearest_intersection(51.0, 1.0) == "INT_02"

    def test_nearest_on_empty_topology_returns_none(self):
        router = IntersectionRouter(NetworkTopology())
        assert router.nearest_intersection(0.0, 0.0) is None

    def test_travel_time_estimate(self, linear_topology):
        router = IntersectionRouter(linear_topology)
        assert router.travel_time_estimate("INT_01", "INT_02", speed_ms=10.0) == pytest.approx(5.0)

    def test_travel_time_no_segment_returns_inf(self, linear_topology):
        router = IntersectionRouter(linear_topology)
        assert router.travel_time_estimate("INT_03", "INT_01", speed_ms=10.0) == float("inf")

    def test_travel_time_zero_speed_returns_inf(self, linear_topology):
        router = IntersectionRouter(linear_topology)
        assert router.travel_time_estimate("INT_01", "INT_02", speed_ms=0.0) == float("inf")


# ─────────────────────────────────────────────
# IntersectionNetwork — registry
# ─────────────────────────────────────────────

class TestIntersectionNetworkRegistry:
    def test_get_manager_known_id(self, linear_network):
        m = linear_network.get_manager("INT_01")
        assert m.intersection_id == "INT_01"

    def test_get_manager_unknown_raises(self, linear_network):
        with pytest.raises(KeyError):
            linear_network.get_manager("DOES_NOT_EXIST")

    def test_all_managers_count(self, linear_network):
        assert len(linear_network.all_managers()) == 3

    def test_intersection_ids(self, linear_network):
        assert set(linear_network.intersection_ids()) == {"INT_01", "INT_02", "INT_03"}

    def test_missing_manager_raises_on_construction(self, linear_topology):
        router = IntersectionRouter(linear_topology)
        # Only supply 2 of 3 managers
        managers = {
            "INT_01": IntersectionManager("INT_01", FIFOPolicy()),
            "INT_02": IntersectionManager("INT_02", FIFOPolicy()),
        }
        with pytest.raises(ValueError, match="INT_03"):
            IntersectionNetwork(linear_topology, managers, router)


# ─────────────────────────────────────────────
# IntersectionNetwork — routing
# ─────────────────────────────────────────────

class TestIntersectionNetworkRouting:
    def test_register_route_populates_sequence(self, linear_network):
        route = linear_network.register_vehicle_route(
            "v1", origin_x=0.0, origin_y=0.0,
            destination_x=100.0, destination_y=0.0,
        )
        assert route.sequence == ["INT_01", "INT_02", "INT_03"]
        assert route.current_index == 0
        assert not route.completed

    def test_current_manager_after_registration(self, linear_network):
        linear_network.register_vehicle_route("v1", 0.0, 0.0, 100.0, 0.0)
        m = linear_network.current_manager_for("v1")
        assert m.intersection_id == "INT_01"

    def test_get_route_returns_stored_route(self, linear_network):
        linear_network.register_vehicle_route("v1", 0.0, 0.0, 50.0, 0.0)
        route = linear_network.get_route("v1")
        assert route is not None
        assert route.vehicle_id == "v1"

    def test_get_route_unregistered_returns_none(self, linear_network):
        assert linear_network.get_route("ghost") is None

    def test_current_manager_unregistered_returns_none(self, linear_network):
        assert linear_network.current_manager_for("ghost") is None


# ─────────────────────────────────────────────
# IntersectionNetwork — request dispatch
# ─────────────────────────────────────────────

class TestIntersectionNetworkDispatch:
    def _make_request(self, vehicle_id: str, tile_id: int = 1, timestep: int = 10) -> ReservationRequest:
        return ReservationRequest(
            vehicle_id=vehicle_id,
            length=4.5,
            width=2.0,
            arrival_time=10.0,
            speed=8.0,
            trajectory=[TileTimePair(tile_id, timestep)],
        )

    def test_handle_request_dispatched_to_correct_manager(self, linear_network):
        linear_network.register_vehicle_route("v1", 0.0, 0.0, 100.0, 0.0)
        result = linear_network.handle_request(self._make_request("v1"), current_time=9.0)
        assert isinstance(result, ReservationGrant)
        assert result.intersection_id == "INT_01"

    def test_handle_request_no_route_returns_deny(self, linear_network):
        result = linear_network.handle_request(self._make_request("ghost"), current_time=9.0)
        assert isinstance(result, ReservationDeny)

    def test_handle_request_conflict_denied_by_manager(self, linear_network):
        linear_network.register_vehicle_route("v1", 0.0, 0.0, 100.0, 0.0)
        linear_network.register_vehicle_route("v2", 0.0, 0.0, 100.0, 0.0)
        # v1 takes tile 1 at timestep 10; v2 requests same slot → conflict
        linear_network.handle_request(self._make_request("v1", tile_id=1, timestep=10), 9.0)
        result = linear_network.handle_request(self._make_request("v2", tile_id=1, timestep=10), 9.0)
        assert isinstance(result, ReservationDeny)


# ─────────────────────────────────────────────
# Handoff protocol
# ─────────────────────────────────────────────

class TestHandoff:
    def test_cleared_returns_next_manager(self, linear_network):
        linear_network.register_vehicle_route("v1", 0.0, 0.0, 100.0, 0.0)
        next_mgr = linear_network.on_vehicle_cleared("v1")
        assert next_mgr is not None
        assert next_mgr.intersection_id == "INT_02"

    def test_cleared_twice_gives_third_manager(self, linear_network):
        linear_network.register_vehicle_route("v1", 0.0, 0.0, 100.0, 0.0)
        linear_network.on_vehicle_cleared("v1")  # INT_01 → INT_02
        next_mgr = linear_network.on_vehicle_cleared("v1")  # INT_02 → INT_03
        assert next_mgr is not None
        assert next_mgr.intersection_id == "INT_03"

    def test_cleared_at_end_returns_none(self, linear_network):
        linear_network.register_vehicle_route("v1", 0.0, 0.0, 100.0, 0.0)
        linear_network.on_vehicle_cleared("v1")  # → INT_02
        linear_network.on_vehicle_cleared("v1")  # → INT_03
        result = linear_network.on_vehicle_cleared("v1")  # completed
        assert result is None

    def test_route_completed_flag_set(self, linear_network):
        linear_network.register_vehicle_route("v1", 0.0, 0.0, 100.0, 0.0)
        for _ in range(3):
            linear_network.on_vehicle_cleared("v1")
        assert linear_network.get_route("v1").completed

    def test_current_manager_none_after_completion(self, linear_network):
        linear_network.register_vehicle_route("v1", 0.0, 0.0, 100.0, 0.0)
        for _ in range(3):
            linear_network.on_vehicle_cleared("v1")
        assert linear_network.current_manager_for("v1") is None

    def test_cleared_unregistered_vehicle_returns_none(self, linear_network):
        assert linear_network.on_vehicle_cleared("ghost") is None

    def test_deregister_removes_route(self, linear_network):
        linear_network.register_vehicle_route("v1", 0.0, 0.0, 100.0, 0.0)
        linear_network.deregister_vehicle("v1")
        assert linear_network.get_route("v1") is None

    def test_active_vehicle_count(self, linear_network):
        linear_network.register_vehicle_route("v1", 0.0, 0.0, 100.0, 0.0)
        linear_network.register_vehicle_route("v2", 0.0, 0.0, 50.0, 0.0)
        assert linear_network.active_vehicle_count() == 2


# ─────────────────────────────────────────────
# Tick orchestration
# ─────────────────────────────────────────────

class TestTick:
    def test_tick_returns_dict_per_manager(self, linear_network):
        freed = linear_network.tick(current_timestep=100)
        assert set(freed.keys()) == {"INT_01", "INT_02", "INT_03"}
        assert all(isinstance(v, int) for v in freed.values())

    def test_tick_releases_expired_reservations(self, linear_network):
        linear_network.register_vehicle_route("v1", 0.0, 0.0, 100.0, 0.0)
        req = ReservationRequest(
            vehicle_id="v1",
            length=4.5, width=2.0,
            arrival_time=10.0, speed=8.0,
            trajectory=[TileTimePair(tile_id=1, timestep=5)],
        )
        linear_network.handle_request(req, 9.0)
        freed = linear_network.tick(current_timestep=10)  # timestep 5 < 10 → expired
        assert freed["INT_01"] >= 1


# ─────────────────────────────────────────────
# Diagnostics
# ─────────────────────────────────────────────

class TestDiagnostics:
    def test_denial_rate_zero_with_no_requests(self, linear_network):
        assert linear_network.network_denial_rate() == 0.0

    def test_denial_rate_with_mixed_results(self, linear_network):
        linear_network.register_vehicle_route("v1", 0.0, 0.0, 100.0, 0.0)
        linear_network.register_vehicle_route("v2", 0.0, 0.0, 100.0, 0.0)
        req1 = ReservationRequest("v1", 4.5, 2.0, 10.0, 8.0, [TileTimePair(1, 10)])
        req2 = ReservationRequest("v2", 4.5, 2.0, 10.0, 8.0, [TileTimePair(1, 10)])
        linear_network.handle_request(req1, 9.0)  # grant
        linear_network.handle_request(req2, 9.0)  # deny (conflict)
        rate = linear_network.network_denial_rate()
        assert 0.0 < rate <= 1.0


# ─────────────────────────────────────────────
# Factory tests
# ─────────────────────────────────────────────

class TestFactory:
    def test_default_ring_has_four_managers(self, ring_network):
        assert len(ring_network.all_managers()) == 4

    def test_default_ring_intersection_ids(self, ring_network):
        ids = set(ring_network.intersection_ids())
        assert ids == {"INT_01", "INT_02", "INT_03", "INT_04"}

    def test_factory_with_custom_policy(self):
        network = IntersectionNetworkFactory.build(policy_factory=FIFOPolicy)
        assert len(network.all_managers()) == 4

    def test_factory_with_custom_topology_config(self):
        config = {
            "intersections": [
                {"id": "A", "x": 0.0, "y": 0.0},
                {"id": "B", "x": 10.0, "y": 0.0},
            ],
            "roads": [
                {"from": "A", "to": "B", "length_m": 10.0},
                {"from": "B", "to": "A", "length_m": 10.0},
            ],
        }
        network = IntersectionNetworkFactory.build(network_config=config)
        assert set(network.intersection_ids()) == {"A", "B"}

    def test_mock_loader_default_topology(self):
        loader = MockTopologyLoader()
        topology = loader.load()
        assert len(topology) == 4
        # Ring should have 8 directed edges (bidirectional between 4 nodes)
        edge_count = sum(len(v) for v in topology.edges.values())
        assert edge_count == 8

    def test_ring_network_routing(self, ring_network):
        route = ring_network.register_vehicle_route(
            "v1", origin_x=0.0, origin_y=0.0,
            destination_x=100.0, destination_y=100.0,
        )
        assert len(route.sequence) >= 2
        assert route.sequence[0] == "INT_01"
        assert route.sequence[-1] == "INT_03"
