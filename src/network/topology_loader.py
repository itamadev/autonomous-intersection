from __future__ import annotations
from abc import ABC, abstractmethod
from typing import Any, Dict, List, Optional, Tuple
from .topology import NetworkTopology, IntersectionNode, RoadSegment


class ITopologyLoader(ABC):
    """
    Strategy interface for topology loading.

    Two concrete implementations:
      - MockTopologyLoader : loads from a Python dict / YAML section (CI, mock runs)
      - SumoNetworkLoader  : reads junctions and roads from a SUMO .net.xml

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



class SumoNetworkLoader(ITopologyLoader):
    """
    Builds a NetworkTopology by reading a SUMO ``.net.xml``.

    A node counts as a managed intersection when at least
    MIN_INCOMING_EDGES roads feed into it. In the ring network the four
    junctions have four incoming edges each, while the outer spawn stubs have
    one — so the threshold separates them without hard-coding any ids, and the
    same loader works unchanged if the network is regenerated with more
    intersections.

    Edge weights are travel times (seconds) rather than raw lengths, so the
    router's Dijkstra search minimises time rather than distance. On a network
    with mixed speed limits those differ, and time is what the KPIs measure.
    """

    MIN_INCOMING_EDGES: int = 3

    def __init__(self, net_file: str = "sumo/network.net.xml") -> None:
        """
        Args:
            net_file: Path to the SUMO network file produced by netconvert.
        """
        self._net_file = net_file

    def load(self) -> NetworkTopology:
        try:
            import sumolib
        except ImportError as exc:                      # pragma: no cover
            raise RuntimeError(
                "SumoNetworkLoader requires sumolib. "
                "Install it with: pip install sumolib"
            ) from exc

        net = sumolib.net.readNet(self._net_file)
        topology = NetworkTopology()

        junctions = [
            node for node in net.getNodes()
            if len(node.getIncoming()) >= self.MIN_INCOMING_EDGES
        ]
        junction_ids = {node.getID() for node in junctions}

        for node in junctions:
            x, y = node.getCoord()
            topology.add_node(IntersectionNode(
                intersection_id=node.getID(),
                world_x=float(x),
                world_y=float(y),
                lane_count=len(node.getIncoming()),
            ))

        for node in junctions:
            for edge in node.getOutgoing():
                target_id = edge.getToNode().getID()
                if target_id not in junction_ids:
                    continue        # a spawn stub, not a managed intersection
                if topology.segment_between(node.getID(), target_id) is not None:
                    continue        # parallel edges between the same pair
                topology.add_edge(RoadSegment(
                    from_id=node.getID(),
                    to_id=target_id,
                    length_m=float(edge.getLength()),
                    speed_limit_ms=float(edge.getSpeed()),
                ))

        return topology


def make_topology_loader(
    net_file: Optional[str] = None,
    network_config: Optional[Dict[str, Any]] = None,
) -> ITopologyLoader:
    """
    Return the appropriate loader for the run being configured.

    The presence of a SUMO network file — not the platform — is the signal:
    a live SUMO run passes one, a mock run does not. That keeps mock runs
    available everywhere, including on a machine with SUMO installed.

    Args:
        net_file:       Path to a SUMO .net.xml, or None for MockTopologyLoader.
        network_config: The ``network`` section of simulation_config.yaml, or None.
    """
    if net_file is not None:
        return SumoNetworkLoader(net_file)
    return MockTopologyLoader(config=network_config)
