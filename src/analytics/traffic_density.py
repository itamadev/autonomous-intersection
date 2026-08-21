"""The four traffic demand levels the comparison sweeps over."""
from __future__ import annotations

from enum import Enum, auto
from typing import Dict


class TrafficDensity(Enum):
    LIGHT      = auto()   # ~200 vehicles/hour
    MODERATE   = auto()   # ~500 vehicles/hour
    HEAVY      = auto()   # ~900 vehicles/hour
    SATURATED  = auto()   # ~1200+ vehicles/hour


# Arrival rate in vehicles per second for each demand level.
DENSITY_SPAWN_RATES: Dict[TrafficDensity, float] = {
    TrafficDensity.LIGHT:     200 / 3600,
    TrafficDensity.MODERATE:  500 / 3600,
    TrafficDensity.HEAVY:     900 / 3600,
    TrafficDensity.SATURATED: 1200 / 3600,
}
