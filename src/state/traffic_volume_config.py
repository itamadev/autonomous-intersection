from __future__ import annotations
import csv
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List


@dataclass
class HourlyVolume:
    hour: int           # 0-23
    vehicles_per_hour: int

    def spawn_rate(self) -> float:
        """Vehicles per second — used to set CARLA's spawn interval."""
        return self.vehicles_per_hour / 3600.0


@dataclass
class TrafficVolumeConfig:
    """
    Loaded from a real-world traffic count CSV (e.g. Tel Aviv open data).
    Used to calibrate VehicleSpawner so simulation density matches
    actual observed traffic rather than arbitrary values.

    Expected CSV columns: hour, vehicles_per_hour
    """
    volumes: List[HourlyVolume] = field(default_factory=list)
    _by_hour: Dict[int, HourlyVolume] = field(default_factory=dict, init=False, repr=False)

    def __post_init__(self) -> None:
        self._by_hour = {v.hour: v for v in self.volumes}

    @classmethod
    def from_csv(cls, path: str | Path) -> "TrafficVolumeConfig":
        path = Path(path)
        if not path.exists():
            raise FileNotFoundError(f"Traffic volume file not found: {path}")

        volumes = []
        with open(path, newline="") as f:
            reader = csv.DictReader(f)
            for row in reader:
                volumes.append(
                    HourlyVolume(
                        hour=int(row["hour"]),
                        vehicles_per_hour=int(row["vehicles_per_hour"]),
                    )
                )
        return cls(volumes=volumes)

    def spawn_rate_at(self, hour: int) -> float:
        """Return vehicles/second for the given hour (0-23)."""
        if hour not in self._by_hour:
            raise KeyError(f"No traffic data for hour {hour}.")
        return self._by_hour[hour].spawn_rate()

    def peak_hour(self) -> HourlyVolume:
        return max(self.volumes, key=lambda v: v.vehicles_per_hour)
