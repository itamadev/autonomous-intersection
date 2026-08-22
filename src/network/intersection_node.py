"""One physical intersection in the road network."""
from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class IntersectionNode:
    """
    One physical intersection in the road network.

    world_x, world_y: world coordinates of the intersection centre (metres).
    intersection_id: unique string matching IntersectionManager.intersection_id.
    lane_count: number of arms (4 for the ring's 4-way junctions).
    """
    intersection_id: str
    world_x: float
    world_y: float
    lane_count: int = 4
