"""A refused reservation, as recorded for analysis."""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class DenyEvent:
    vehicle_id: str
    intersection_id: str
    sim_time: float
    reason: str
