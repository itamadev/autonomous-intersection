"""Topology loader backed by a static configuration dict."""
from __future__ import annotations

from typing import Any, Dict, Optional

from src.network.intersection_node import IntersectionNode
from src.network.road_segment import RoadSegment
from src.network.topology import NetworkTopology
from src.network.topology_loader import ITopologyLoader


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
