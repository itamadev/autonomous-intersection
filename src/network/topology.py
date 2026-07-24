from __future__ import annotations
from dataclasses import dataclass, field
from typing import Dict, List, Optional


@dataclass(frozen=True)
class IntersectionNode:
    """
    One physical intersection in the road network.

    world_x, world_y: CARLA world coordinates of the intersection centre (metres).
    intersection_id: unique string matching IntersectionManager.intersection_id.
    lane_count: number of arms (4 for Town05 4-way intersections).
    """
    intersection_id: str
    world_x: float
    world_y: float
    lane_count: int = 4


@dataclass(frozen=True)
class RoadSegment:
    """
    Directed edge between two intersections.

    from_id / to_id: intersection_id values matching IntersectionNode.intersection_id.
    length_m: road segment length in metres (used for routing cost and ETA estimation).
    speed_limit_ms: speed limit on this segment in m/s.
    """
    from_id: str
    to_id: str
    length_m: float
    speed_limit_ms: float = 8.0


@dataclass
class NetworkTopology:
    """
    Directed graph of intersections and road segments.

    Adjacency is stored in two forms for O(1) lookup:
      - nodes: Dict[intersection_id → IntersectionNode]
      - edges: Dict[from_id → List[RoadSegment]]  (adjacency list)
      - reverse_edges: Dict[to_id → List[RoadSegment]]  (for upstream lookup)

    Mutable only during construction via NetworkTopologyLoader.
    """
    nodes: Dict[str, IntersectionNode] = field(default_factory=dict)
    edges: Dict[str, List[RoadSegment]] = field(default_factory=dict)
    reverse_edges: Dict[str, List[RoadSegment]] = field(default_factory=dict)

    def add_node(self, node: IntersectionNode) -> None:
        self.nodes[node.intersection_id] = node
        self.edges.setdefault(node.intersection_id, [])
        self.reverse_edges.setdefault(node.intersection_id, [])

    def add_edge(self, segment: RoadSegment) -> None:
        """Register a directed road segment. Both endpoints must already be nodes."""
        if segment.from_id not in self.nodes:
            raise KeyError(f"Source node '{segment.from_id}' not in topology.")
        if segment.to_id not in self.nodes:
            raise KeyError(f"Target node '{segment.to_id}' not in topology.")
        self.edges[segment.from_id].append(segment)
        self.reverse_edges[segment.to_id].append(segment)

    def neighbours(self, intersection_id: str) -> List[str]:
        """Return intersection_ids reachable directly from intersection_id."""
        return [seg.to_id for seg in self.edges.get(intersection_id, [])]

    def segment_between(self, from_id: str, to_id: str) -> Optional[RoadSegment]:
        """Return the RoadSegment from from_id to to_id, or None."""
        for seg in self.edges.get(from_id, []):
            if seg.to_id == to_id:
                return seg
        return None

    def __len__(self) -> int:
        return len(self.nodes)

    def __repr__(self) -> str:
        edge_count = sum(len(v) for v in self.edges.values())
        return f"NetworkTopology(nodes={len(self.nodes)}, edges={edge_count})"
