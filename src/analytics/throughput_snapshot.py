"""One throughput measurement at one intersection."""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class ThroughputSnapshot:
    sim_time: float
    intersection_id: str
    vehicles_per_minute: float
