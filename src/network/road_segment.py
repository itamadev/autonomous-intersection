"""A directed road between two intersections."""
from __future__ import annotations

from dataclasses import dataclass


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
