from __future__ import annotations
from abc import ABC, abstractmethod
from typing import Any, Dict, List, Optional, Tuple
from .topology import NetworkTopology, IntersectionNode, RoadSegment


class ITopologyLoader(ABC):
    """
    Strategy interface for topology loading.

    Two concrete implementations:
      - MockTopologyLoader  : loads from a Python dict / YAML section (macOS, CI)
      - CarlaTopologyLoader : walks CARLA's waypoint graph (Ubuntu/Windows)

    Separating loaders (rather than a single if-branch) allows each to be tested
    in isolation and swapped without touching any caller.
    """

    @abstractmethod
    def load(self) -> NetworkTopology:
        """Build and return a fully populated NetworkTopology. Must be idempotent."""


class MockTopologyLoader(ITopologyLoader):
    """
    Builds a NetworkTopology from a static configuration dict.

    Expected dict schema (matches the ``network`` section of simulation_config.yaml):
        intersections:
          - id: "INT_01"
            x: 0.0
            y: 0.0
        roads:
          - from: "INT_01"
            to: "INT_02"
            length_m: 100.0
            speed_limit_ms: 8.0

    If no config is provided, DEFAULT_TOPOLOGY (a 4-intersection bidirectional ring)
    is used so the system runs end-to-end without any config file.
    """

    DEFAULT_TOPOLOGY: Dict[str, Any] = {
        "intersections": [
            {"id": "INT_01", "x":   0.0, "y":   0.0},
            {"id": "INT_02", "x": 100.0, "y":   0.0},
            {"id": "INT_03", "x": 100.0, "y": 100.0},
            {"id": "INT_04", "x":   0.0, "y": 100.0},
        ],
        "roads": [
            {"from": "INT_01", "to": "INT_02", "length_m": 100.0},
            {"from": "INT_02", "to": "INT_01", "length_m": 100.0},
            {"from": "INT_02", "to": "INT_03", "length_m": 100.0},
            {"from": "INT_03", "to": "INT_02", "length_m": 100.0},
            {"from": "INT_03", "to": "INT_04", "length_m": 100.0},
            {"from": "INT_04", "to": "INT_03", "length_m": 100.0},
            {"from": "INT_04", "to": "INT_01", "length_m": 100.0},
            {"from": "INT_01", "to": "INT_04", "length_m": 100.0},
        ],
    }

    def __init__(self, config: Optional[Dict[str, Any]] = None) -> None:
        """
        Args:
            config: parsed dict from the ``network`` section of simulation_config.yaml.
                    Falls back to DEFAULT_TOPOLOGY (4-intersection ring) if None.
        """
        self._config = config or self.DEFAULT_TOPOLOGY

    def load(self) -> NetworkTopology:
        topology = NetworkTopology()

        for idata in self._config.get("intersections", []):
            topology.add_node(IntersectionNode(
                intersection_id=idata["id"],
                world_x=float(idata.get("x", 0.0)),
                world_y=float(idata.get("y", 0.0)),
                lane_count=int(idata.get("lane_count", 4)),
            ))

        for rdata in self._config.get("roads", []):
            topology.add_edge(RoadSegment(
                from_id=rdata["from"],
                to_id=rdata["to"],
                length_m=float(rdata["length_m"]),
                speed_limit_ms=float(rdata.get("speed_limit_ms", 8.0)),
            ))

        return topology


class CarlaTopologyLoader(ITopologyLoader):
    """
    Discovers 4-way intersections by analysing CARLA's waypoint graph.

    Algorithm:
      1. Sample the map at 2m intervals: world.get_map().generate_waypoints(2.0)
      2. Group waypoints by junction_id; junctions with >= 4 distinct road_ids are 4-way.
      3. Compute the centroid of each qualifying junction's waypoints.
      4. BFS from each junction's exit waypoints to find directly connected junctions;
         record directed edges with measured path length.

    Raises RuntimeError if the carla package is not importable.
    Use MockTopologyLoader on macOS / in CI.
    """

    def __init__(self, carla_world: Any) -> None:
        try:
            import carla  # type: ignore
            self._carla = carla
        except ImportError:
            raise RuntimeError(
                "CarlaTopologyLoader requires the carla package. "
                "Use MockTopologyLoader on macOS."
            )
        self._world = carla_world

    def load(self) -> NetworkTopology:
        topology = NetworkTopology()
        carla_map = self._world.get_map()

        junction_centroids = self._discover_junctions(carla_map)
        for jid, (cx, cy) in junction_centroids.items():
            topology.add_node(IntersectionNode(
                intersection_id=f"INT_{jid}",
                world_x=cx,
                world_y=cy,
            ))

        self._connect_junctions(topology, carla_map, junction_centroids)
        return topology

    def _discover_junctions(
        self, carla_map: Any
    ) -> Dict[int, Tuple[float, float]]:
        """Return {junction_id: (centroid_x, centroid_y)} for all 4-way junctions."""
        waypoints = carla_map.generate_waypoints(2.0)
        junction_waypoints: Dict[int, List[Any]] = {}

        for wp in waypoints:
            if wp.is_junction:
                jid = wp.get_junction().id
                junction_waypoints.setdefault(jid, []).append(wp)

        centroids: Dict[int, Tuple[float, float]] = {}
        for jid, wps in junction_waypoints.items():
            road_ids = {wp.road_id for wp in wps}
            if len(road_ids) >= 4:
                cx = sum(wp.transform.location.x for wp in wps) / len(wps)
                cy = sum(wp.transform.location.y for wp in wps) / len(wps)
                centroids[jid] = (cx, cy)

        return centroids

    def _connect_junctions(
        self,
        topology: NetworkTopology,
        carla_map: Any,
        centroids: Dict[int, Tuple[float, float]],
    ) -> None:
        """
        Add directed RoadSegment edges between junctions that are road-connected.

        Two junctions A and B are connected if a waypoint chain starting at A's
        boundary reaches B's boundary without passing through a third junction.
        """
        junction_ids = set(centroids.keys())

        for source_jid, (sx, sy) in centroids.items():
            source_iid = f"INT_{source_jid}"
            # Get exit waypoints from this junction
            junction = None
            for wp in carla_map.generate_waypoints(2.0):
                if wp.is_junction and wp.get_junction().id == source_jid:
                    junction = wp.get_junction()
                    break
            if junction is None:
                continue

            exit_waypoints = [wp_pair[1] for wp_pair in junction.get_waypoints(
                self._carla.LaneType.Driving
            )]

            for exit_wp in exit_waypoints:
                path_length = 0.0
                current = exit_wp
                visited_junctions = {source_jid}

                while current is not None:
                    nexts = current.next(2.0)
                    if not nexts:
                        break
                    current = nexts[0]
                    path_length += 2.0

                    if current.is_junction:
                        target_jid = current.get_junction().id
                        if target_jid in junction_ids and target_jid not in visited_junctions:
                            target_iid = f"INT_{target_jid}"
                            if topology.segment_between(source_iid, target_iid) is None:
                                topology.add_edge(RoadSegment(
                                    from_id=source_iid,
                                    to_id=target_iid,
                                    length_m=path_length,
                                ))
                            break
                        visited_junctions.add(target_jid)


def make_topology_loader(
    carla_world: Any = None,
    network_config: Optional[Dict[str, Any]] = None,
) -> ITopologyLoader:
    """
    Return the appropriate loader based on environment.

    Checks carla_world presence (not platform) — the correct signal is whether
    we have a live CARLA world, regardless of OS. This also lets Ubuntu tests
    use MockTopologyLoader when CARLA isn't running.

    Args:
        carla_world:    A live carla.World, or None (triggers MockTopologyLoader).
        network_config: The ``network`` section of simulation_config.yaml, or None.
    """
    if carla_world is not None:
        return CarlaTopologyLoader(carla_world)
    return MockTopologyLoader(config=network_config)
