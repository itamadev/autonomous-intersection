"""Observed vehicle count for one hour of the day."""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class HourlyVolume:
    hour: int           # 0-23
    vehicles_per_hour: int

    def spawn_rate(self) -> float:
        """Vehicles per second — used to set the spawn interval."""
        return self.vehicles_per_hour / 3600.0

    def __post_init__(self) -> None:
        if not 0 <= self.hour <= 23:
            raise ValueError(f"hour must be between 0 and 23, got {self.hour}.")
        if self.vehicles_per_hour < 0:
            raise ValueError(
                f"vehicles_per_hour cannot be negative, got {self.vehicles_per_hour}."
            )
