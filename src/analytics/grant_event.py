"""A granted reservation, as recorded for analysis."""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class GrantEvent:
    vehicle_id: str
    intersection_id: str
    sim_time: float
    wait_time: float        # seconds from first request to grant
    trajectory_length: int  # number of tiles reserved
