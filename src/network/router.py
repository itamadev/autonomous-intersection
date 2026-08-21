from __future__ import annotations
import heapq
from typing import Dict, List, Optional
from src.network.topology import NetworkTopology


class IntersectionRouter:
    """
    Computes optimal routes through the intersection graph.

    Uses Dijkstra with road segment length as the cost metric.
    Stateless — holds only a topology reference; all queries are pure functions.

    Dijkstra over BFS: road segments have heterogeneous lengths; minimum-distance
    path correlates with minimum travel time, which VehicleAgent needs for ETA.
    """

    def __init__(self, topology: NetworkTopology) -> None:
        self._topology = topology

    def route(self, origin_intersection_id: str, destination_intersection_id: str) -> List[str]:
        """
        Return the ordered list of intersection_ids from origin to destination
        (inclusive of both endpoints). Returns [] if no path exists.

        Example:
            route("INT_01", "INT_03") → ["INT_01", "INT_02", "INT_03"]
        """
        # An unknown endpoint is "no route", not a crash. Callers treat an
        # empty path as unroutable already; letting a raw KeyError escape from
        # the distance table would surface as an unrelated failure much later.
        if (
            origin_intersection_id not in self._topology.nodes
            or destination_intersection_id not in self._topology.nodes
        ):
            return []

        if origin_intersection_id == destination_intersection_id:
            return [origin_intersection_id]

        dist: Dict[str, float] = {nid: float("inf") for nid in self._topology.nodes}
        prev: Dict[str, Optional[str]] = {nid: None for nid in self._topology.nodes}
        dist[origin_intersection_id] = 0.0

        heap = [(0.0, origin_intersection_id)]

        while heap:
            current_cost, current = heapq.heappop(heap)
            if current_cost > dist[current]:
                continue
            if current == destination_intersection_id:
                break
            for segment in self._topology.edges.get(current, []):
                new_cost = current_cost + segment.length_m
                if new_cost < dist[segment.to_id]:
                    dist[segment.to_id] = new_cost
                    prev[segment.to_id] = current
                    heapq.heappush(heap, (new_cost, segment.to_id))

        if dist[destination_intersection_id] == float("inf"):
            return []

        path: List[str] = []
        node: Optional[str] = destination_intersection_id
        while node is not None:
            path.append(node)
            node = prev[node]
        path.reverse()
        return path

    def nearest_intersection(self, world_x: float, world_y: float) -> Optional[str]:
        """
        Return the intersection_id of the node closest to (world_x, world_y).
        Used to map vehicle spawn/destination coordinates to graph nodes.
        Returns None if the topology is empty.
        """
        best_id: Optional[str] = None
        best_dist = float("inf")
        for node in self._topology.nodes.values():
            d = (node.world_x - world_x) ** 2 + (node.world_y - world_y) ** 2
            if d < best_dist:
                best_dist = d
                best_id = node.intersection_id
        return best_id

    def travel_time_estimate(self, from_id: str, to_id: str, speed_ms: float) -> float:
        """
        Estimate travel time in seconds along the direct road segment between two nodes.
        Used by VehicleAgent to compute arrival_time in ReservationRequest.
        Returns infinity if no direct segment exists or speed is zero.
        """
        segment = self._topology.segment_between(from_id, to_id)
        if segment is None or speed_ms <= 0:
            return float("inf")
        return segment.length_m / speed_ms
