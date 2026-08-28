from __future__ import annotations
import csv
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List
from src.config.config_error import ConfigError
from src.config.required_file import TRAFFIC_CSV_REMEDY, require_file
from src.state.hourly_volume import HourlyVolume

# Key csv.DictReader collects any values past the last header column under.
_EXTRA_FIELDS = "__extra__"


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
        """
        Read an hourly traffic count file.

        Raises:
            ConfigError: if the file is missing, or any row is unreadable. Every
                         bad row is reported together, naming the file and the
                         row — the same treatment a malformed simulation config
                         gets, and what main.py's handler is written to catch.
                         A raw KeyError from a renamed column escaped it.
        """
        require_file(str(path), "Traffic volume data", TRAFFIC_CSV_REMEDY)

        volumes = []
        problems: List[str] = []
        with open(path, newline="") as f:
            reader = csv.DictReader(f, restkey=_EXTRA_FIELDS)
            # Row 1 is the header, so the first record is row 2 — which is what
            # an editor shows and what the reader has to be pointed at.
            for line_number, row in enumerate(reader, start=2):
                if row.get(_EXTRA_FIELDS):
                    # More values than the header has columns. Usually a number
                    # written with a thousands separator — "9,1,200" reads as
                    # hour 9 at 1 veh/hr, with the 200 dropped — so it is a
                    # silently wrong figure rather than a harmless extra.
                    problems.append(
                        f"row {line_number} has more values than the header: "
                        f"{row[_EXTRA_FIELDS]}"
                    )
                    continue
                try:
                    volumes.append(
                        HourlyVolume(
                            hour=int(row["hour"]),
                            vehicles_per_hour=int(row["vehicles_per_hour"]),
                        )
                    )
                except KeyError as exc:
                    # A renamed or missing column. Reported once per row it
                    # affects, naming the column, rather than escaping as a bare
                    # KeyError from inside the stdlib csv reader.
                    problems.append(
                        f"row {line_number} has no {exc.args[0]!r} column"
                    )
                except (TypeError, ValueError) as exc:
                    # TypeError as well as ValueError: csv.DictReader pads a
                    # short row with None, so a dropped trailing value reaches
                    # int() as None and used to escape as a raw TypeError.
                    problems.append(f"row {line_number} is unreadable: {exc}")

        if problems:
            raise ConfigError(problems, str(path))
        return cls(volumes=volumes)

    def hours(self) -> List[int]:
        """Hours the dataset carries a measurement for, in order."""
        return sorted(self._by_hour)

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
