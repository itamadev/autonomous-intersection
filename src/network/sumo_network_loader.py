"""Topology loader that reads a SUMO .net.xml road network."""
from __future__ import annotations

from src.config.required_file import NET_FILE_REMEDY, require_file
from src.network.intersection_node import IntersectionNode
from src.network.road_segment import RoadSegment
from src.network.topology import NetworkTopology
from src.network.topology_loader import ITopologyLoader


class SumoNetworkLoader(ITopologyLoader):
    """
    Builds a NetworkTopology by reading a SUMO ``.net.xml``.

    A node counts as a managed intersection when at least
    MIN_INCOMING_EDGES roads feed into it. In the ring network the four
    junctions have four incoming edges each, while the outer spawn stubs have
    one — so the threshold separates them without hard-coding any ids, and the
    same loader works unchanged if the network is regenerated with more
    intersections.

    Edge weight is the segment length in metres, which is what
    IntersectionRouter uses as its Dijkstra cost. Speed limit is carried
    alongside so a caller can derive travel time, but the router minimises
    distance. On this network every road shares one speed limit, so the two
    orderings coincide; on a network with mixed limits they would not, and
    minimising time would be the better choice.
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

        net = sumolib.net.readNet(
            require_file(self._net_file, "SUMO network", NET_FILE_REMEDY)
        )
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
