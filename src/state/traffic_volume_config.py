from __future__ import annotations
import csv
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List
from src.config.required_file import TRAFFIC_CSV_REMEDY, require_file
from src.state.hourly_volume import HourlyVolume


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
        require_file(str(path), "Traffic volume data", TRAFFIC_CSV_REMEDY)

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
        """
        The busiest hour on record.

        Raises:
            ValueError: if no volumes are loaded. An empty dataset is a missing
                        input file, not a day with no traffic, and max()'s own
                        message says nothing about traffic data.
        """
        if not self.volumes:
            raise ValueError(
                "No traffic volumes loaded — cannot determine the peak hour."
            )
        return max(self.volumes, key=lambda v: v.vehicles_per_hour)
