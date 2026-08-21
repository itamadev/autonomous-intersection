from __future__ import annotations
from dataclasses import dataclass, field
from typing import Dict, List, Optional
from src.network.intersection_node import IntersectionNode
from src.network.road_segment import RoadSegment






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
