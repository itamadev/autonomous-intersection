"""Validated access to simulation_config.yaml."""
from __future__ import annotations

import copy
import difflib
from pathlib import Path
from typing import Any, Dict, List, Optional, Union

import yaml

from src.config.config_error import ConfigError

Number = Union[int, float]

# Top-level sections the loader understands. A key outside this set is almost
# always a typo, and silently ignoring it is the worst outcome: the run uses a
# default while the author believes their setting took effect.
_KNOWN_SECTIONS = {
    "simulation", "sumo", "tile_grid", "scheduling",
    "vehicle", "scenario", "traffic_volume_csv", "network",
}

# Keys each section understands. A typo one level down is exactly as damaging as
# one at the top — the run uses the default while the author believes their
# setting took effect — and for a long time only the top level was checked.
#
# Sections whose keys are open-ended are absent: 'scenario.densities' is keyed by
# level name and 'network' by structure, both validated by their own rules.
_KNOWN_KEYS: Dict[str, set] = {
    "simulation": {"tick_rate"},
    "sumo": {"config_file", "net_file", "gui"},
    "tile_grid": {"rows", "cols", "tile_size_m"},
    "scheduling": {"policy", "retry_buffer_seconds", "late_arrival_threshold"},
    "vehicle": {"approach_distance_m", "default_speed_ms", "emergency_share"},
    "scenario": {"duration_seconds", "densities"},
}

# Keys the mock topology understands, checked the same way. Left out of
# _KNOWN_KEYS because these live one level deeper, inside two lists.
_KNOWN_NETWORK_KEYS = {"intersections", "roads"}
_KNOWN_INTERSECTION_KEYS = {"id", "x", "y", "lane_count"}
_KNOWN_ROAD_KEYS = {"from", "to", "length_m", "speed_limit_ms"}

# Settings a command-line flag may replace, mapped to where they live in the
# file. Overrides go through the same validation as file values, so a flag can
# be rejected for exactly the reasons a file entry can.
_OVERRIDABLE: Dict[str, tuple] = {
    "tick_rate": ("simulation", "tick_rate"),
    "scenario_duration_s": ("scenario", "duration_seconds"),
    "scheduling_policy": ("scheduling", "policy"),
    "sumo_gui": ("sumo", "gui"),
    "sumo_net_file": ("sumo", "net_file"),
    "emergency_share": ("vehicle", "emergency_share"),
}

_DEFAULTS: Dict[str, Any] = {
    "tick_rate": 20,
    "rows": 10,
    "cols": 10,
    # 10 x 2.2m spans 22m, which covers the 20.8m junction box netconvert
    # generates. The same figure as TileGrid's own default and as the shipped
    # YAML: a smaller grid is worse than a coarse one, because plan_from_path
    # drops the samples that fall outside it and those parts of a crossing are
    # then never reserved at all.
    "tile_size_m": 2.2,
    "duration_seconds": 300,
    "config_file": "sumo/simulation.sumocfg",
    "net_file": "sumo/network.net.xml",
    "gui": False,
    "traffic_volume_csv": "config/traffic_volume.csv",
    "approach_distance_m": 50.0,
    "default_speed_ms": 8.0,
    "retry_buffer_seconds": 1.0,
    "late_arrival_threshold": 0.5,
    "policy": "fifo",
    "emergency_share": 0.0,
}

# Demand in vehicles/hour for each named density level.
_DEFAULT_DENSITIES: Dict[str, float] = {
    "light": 200.0, "moderate": 500.0, "heavy": 900.0, "saturated": 1200.0,
}

# Scheduling policies that exist. Naming anything else fails loudly rather than
# silently falling back to FIFO and reporting the results as that policy's.
_SUPPORTED_POLICIES = {"fifo", "priority"}


class SimulationConfig:
    """
    Type-checked, range-checked view over the YAML configuration.

    Every consumer reads settings through typed properties rather than digging
    into nested dictionaries, so a malformed file fails once, at load, with a
    message naming the offending key — instead of surfacing later as a
    ZeroDivisionError deep inside the tick loop, or as a silently wrong run.

    Validation is total: all problems are collected and reported together.

    Usage:
        config = SimulationConfig.load("config/simulation_config.yaml")
        runner = make_scenario_runner(config, use_sumo=True)
    """

    def __init__(self, data: Optional[Dict[str, Any]] = None, path: str = "") -> None:
        """
        Args:
            data: Parsed YAML mapping. None or {} is valid and yields defaults.
            path: Source path, used only to make error messages locatable.

        Raises:
            ConfigError: listing every problem found.
        """
        self._path = path
        self._raw: Dict[str, Any] = {} if data is None else data
        self._problems: List[str] = []

        if not isinstance(self._raw, dict):
            raise ConfigError(
                [f"file must contain a mapping of sections, "
                 f"found {type(self._raw).__name__}"],
                path,
            )

        self._warn_unknown_sections()
        self._warn_unknown_keys()
        self._validate()

        if self._problems:
            raise ConfigError(self._problems, path)

    # ------------------------------------------------------------------
    # Construction
    # ------------------------------------------------------------------

    @classmethod
    def load(cls, path: Union[str, Path]) -> "SimulationConfig":
        """
        Read and validate a YAML configuration file.

        Raises:
            ConfigError: if the file is missing, unparseable, or invalid.
        """
        path = Path(path)
        if not path.exists():
            raise ConfigError([f"configuration file not found: {path}"], str(path))

        try:
            with open(path) as handle:
                data = yaml.safe_load(handle)
        except yaml.YAMLError as exc:
            raise ConfigError([f"file is not valid YAML: {exc}"], str(path)) from exc

        return cls(data, path=str(path))

    @classmethod
    def defaults(cls) -> "SimulationConfig":
        """A configuration with every setting at its default. Useful in tests."""
        return cls({})

    # ------------------------------------------------------------------
    # Validation
    # ------------------------------------------------------------------

    def _warn_unknown_sections(self) -> None:
        for key in self._raw:
            if key not in _KNOWN_SECTIONS:
                closest = self._closest(str(key), _KNOWN_SECTIONS)
                suggestion = f" (did you mean '{closest}'?)" if closest else ""
                self._problems.append(f"unknown top-level section '{key}'{suggestion}")

    def _warn_unknown_keys(self) -> None:
        """
        Reject a mistyped setting inside a known section.

        The same reasoning as _warn_unknown_sections, applied one level down,
        where it was missing: `vehicle.aproach_distance_m` validated cleanly and
        the run used the 50 m default while the author believed they had set 60.
        A silently ignored setting is the worst outcome this class can produce,
        because the results are filed under a configuration that never ran.
        """
        for section, known in _KNOWN_KEYS.items():
            value = self._raw.get(section)
            if not isinstance(value, dict):
                continue        # absent, or already reported by _section()
            for key in value:
                if key in known:
                    continue
                closest = self._closest(str(key), known)
                suggestion = f" (did you mean '{closest}'?)" if closest else ""
                self._problems.append(
                    f"unknown setting '{section}.{key}'{suggestion}"
                )

    @staticmethod
    def _closest(key: str, known: set) -> Optional[str]:
        """Nearest known name, for a typo hint. None if nothing is close."""
        matches = difflib.get_close_matches(key, sorted(known), n=1, cutoff=0.6)
        return matches[0] if matches else None

    def _validate(self) -> None:
        self._section("simulation")
        self._section("sumo")
        self._section("tile_grid")
        self._section("scenario")
        self._section("vehicle")
        self._section("scheduling")

        self._positive_int("simulation", "tick_rate")
        self._positive_int("tile_grid", "rows")
        self._positive_int("tile_grid", "cols")
        self._positive_number("tile_grid", "tile_size_m")
        self._positive_int("scenario", "duration_seconds")
        self._positive_number("vehicle", "approach_distance_m")
        self._positive_number("vehicle", "default_speed_ms")
        self._fraction("vehicle", "emergency_share")
        self._positive_number("scheduling", "retry_buffer_seconds")
        self._positive_number("scheduling", "late_arrival_threshold")

        self._text("sumo", "config_file")
        self._text("sumo", "net_file")
        self._flag("sumo", "gui")

        self._validate_policy()
        self._validate_densities()
        self._top_level_text("traffic_volume_csv")
        self._validate_network()

    def _validate_policy(self) -> None:
        value = self._section("scheduling").get("policy")
        if value is None:
            return
        if not isinstance(value, str):
            self._problems.append(
                f"'scheduling.policy' must be text, found {type(value).__name__}"
            )
        elif value.lower() not in _SUPPORTED_POLICIES:
            supported = ", ".join(sorted(_SUPPORTED_POLICIES))
            self._problems.append(
                f"'scheduling.policy' is '{value}', which is not implemented. "
                f"Supported: {supported}"
            )

    def _validate_densities(self) -> None:
        """
        Every named density must be a positive demand in vehicles per hour.

        Unknown names are rejected rather than ignored: the sweep runs a fixed
        set of levels, so a name outside it would silently never be run.
        """
        densities = self._section("scenario").get("densities")
        if densities is None:
            return
        if not isinstance(densities, dict):
            self._problems.append(
                f"'scenario.densities' must be a mapping of level to "
                f"vehicles/hour, found {type(densities).__name__}"
            )
            return
        for name, value in densities.items():
            label = f"scenario.densities.{name}"
            if str(name).lower() not in _DEFAULT_DENSITIES:
                known = ", ".join(sorted(_DEFAULT_DENSITIES))
                self._problems.append(f"'{label}' is not a known level. Known: {known}")
            elif isinstance(value, bool) or not isinstance(value, (int, float)):
                self._problems.append(
                    f"'{label}' must be a number, found {type(value).__name__}"
                )
            elif value <= 0:
                self._problems.append(f"'{label}' must be greater than 0, found {value}")

    def _section(self, name: str) -> Dict[str, Any]:
        """Return a section as a mapping, recording a problem if it is not one."""
        value = self._raw.get(name)
        if value is None:
            return {}
        if not isinstance(value, dict):
            self._problems.append(
                f"'{name}' must be a mapping of settings, "
                f"found {type(value).__name__}"
            )
            return {}
        return value

    def _positive_int(self, section: str, key: str) -> None:
        value = self._section(section).get(key)
        if value is None:
            return
        # bool is a subclass of int; `tick_rate: true` is a mistake, not 1.
        if isinstance(value, bool) or not isinstance(value, int):
            self._problems.append(
                f"'{section}.{key}' must be a whole number, "
                f"found {type(value).__name__} ({value!r})"
            )
        elif value <= 0:
            self._problems.append(f"'{section}.{key}' must be greater than 0, found {value}")

    def _positive_number(self, section: str, key: str) -> None:
        value = self._section(section).get(key)
        if value is None:
            return
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            self._problems.append(
                f"'{section}.{key}' must be a number, "
                f"found {type(value).__name__} ({value!r})"
            )
        elif value <= 0:
            self._problems.append(f"'{section}.{key}' must be greater than 0, found {value}")

    def _fraction(self, section: str, key: str) -> None:
        """A proportion: a number from 0 to 1 inclusive."""
        value = self._section(section).get(key)
        if value is None:
            return
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            self._problems.append(
                f"'{section}.{key}' must be a number, "
                f"found {type(value).__name__} ({value!r})"
            )
        elif not 0.0 <= value <= 1.0:
            self._problems.append(
                f"'{section}.{key}' must be between 0 and 1, found {value}"
            )

    def _text(self, section: str, key: str) -> None:
        value = self._section(section).get(key)
        if value is not None and not isinstance(value, str):
            self._problems.append(
                f"'{section}.{key}' must be text, found {type(value).__name__} ({value!r})"
            )

    def _flag(self, section: str, key: str) -> None:
        value = self._section(section).get(key)
        if value is not None and not isinstance(value, bool):
            self._problems.append(
                f"'{section}.{key}' must be true or false, "
                f"found {type(value).__name__} ({value!r})"
            )

    def _top_level_text(self, key: str) -> None:
        value = self._raw.get(key)
        if value is not None and not isinstance(value, str):
            self._problems.append(
                f"'{key}' must be text, found {type(value).__name__} ({value!r})"
            )

    def _validate_network(self) -> None:
        """
        Check the mock topology section.

        Only structure is checked here — that intersections have ids and
        coordinates and that roads reference declared intersections. Whether the
        resulting graph is sensible is the topology loader's concern.
        """
        network = self._raw.get("network")
        if network is None:
            return
        if not isinstance(network, dict):
            self._problems.append(
                f"'network' must be a mapping with 'intersections' and 'roads', "
                f"found {type(network).__name__}"
            )
            return

        self._reject_unknown(network, _KNOWN_NETWORK_KEYS, "network")
        ids = self._validate_intersections(network.get("intersections"))
        self._validate_roads(network.get("roads"), ids)

    def _reject_unknown(self, entry: dict, known: set, label: str) -> None:
        """
        Report any key outside the known set, with a suggestion.

        The network section used to be exempt, so a mistyped 'roads' was
        silently dropped: the topology loaded with its nodes and no edges, every
        route came back empty, and the run reported near-zeros with no hint that
        the road network had been discarded.
        """
        for key in entry:
            if key in known:
                continue
            closest = self._closest(str(key), known)
            suggestion = f" (did you mean '{closest}'?)" if closest else ""
            self._problems.append(f"unknown setting '{label}.{key}'{suggestion}")

    def _validate_intersections(self, entries: Any) -> set:
        ids: set = set()
        if entries is None:
            return ids
        if not isinstance(entries, list):
            self._problems.append(
                f"'network.intersections' must be a list, found {type(entries).__name__}"
            )
            return ids

        for index, entry in enumerate(entries):
            label = f"network.intersections[{index}]"
            if not isinstance(entry, dict):
                self._problems.append(f"'{label}' must be a mapping, "
                                      f"found {type(entry).__name__}")
                continue
            self._reject_unknown(entry, _KNOWN_INTERSECTION_KEYS, label)
            identifier = entry.get("id")
            if not isinstance(identifier, str) or not identifier:
                self._problems.append(f"'{label}.id' must be a non-empty name")
            else:
                if identifier in ids:
                    self._problems.append(f"'{label}.id' duplicates '{identifier}'")
                ids.add(identifier)
            for axis in ("x", "y"):
                value = entry.get(axis)
                if value is not None and (
                    isinstance(value, bool) or not isinstance(value, (int, float))
                ):
                    self._problems.append(
                        f"'{label}.{axis}' must be a number, found {type(value).__name__}"
                    )
        return ids

    def _validate_roads(self, entries: Any, known_ids: set) -> None:
        if entries is None:
            return
        if not isinstance(entries, list):
            self._problems.append(
                f"'network.roads' must be a list, found {type(entries).__name__}"
            )
            return

        for index, entry in enumerate(entries):
            label = f"network.roads[{index}]"
            if not isinstance(entry, dict):
                self._problems.append(f"'{label}' must be a mapping, "
                                      f"found {type(entry).__name__}")
                continue
            self._reject_unknown(entry, _KNOWN_ROAD_KEYS, label)

            for end in ("from", "to"):
                target = entry.get(end)
                if not isinstance(target, str) or not target:
                    self._problems.append(f"'{label}.{end}' must name an intersection")
                elif known_ids and target not in known_ids:
                    self._problems.append(
                        f"'{label}.{end}' refers to unknown intersection '{target}'"
                    )

            length = entry.get("length_m")
            if length is None:
                self._problems.append(f"'{label}.length_m' is required")
            elif isinstance(length, bool) or not isinstance(length, (int, float)):
                self._problems.append(
                    f"'{label}.length_m' must be a number, found {type(length).__name__}"
                )
            elif length <= 0:
                self._problems.append(f"'{label}.length_m' must be greater than 0, "
                                      f"found {length}")

    # ------------------------------------------------------------------
    # Typed accessors
    # ------------------------------------------------------------------

    def _get(self, section: str, key: str) -> Any:
        value = self._raw.get(section)
        if isinstance(value, dict) and value.get(key) is not None:
            return value[key]
        return _DEFAULTS[key]

    @property
    def tick_rate(self) -> int:
        """Simulation steps per second."""
        return int(self._get("simulation", "tick_rate"))

    @property
    def tick_duration(self) -> float:
        """Seconds per step. Safe because tick_rate is validated as positive."""
        return 1.0 / self.tick_rate

    @property
    def tile_rows(self) -> int:
        return int(self._get("tile_grid", "rows"))

    @property
    def tile_cols(self) -> int:
        return int(self._get("tile_grid", "cols"))

    @property
    def tile_size_m(self) -> float:
        return float(self._get("tile_grid", "tile_size_m"))

    @property
    def scenario_duration_s(self) -> int:
        return int(self._get("scenario", "duration_seconds"))

    @property
    def approach_distance_m(self) -> float:
        return float(self._get("vehicle", "approach_distance_m"))

    @property
    def default_speed_ms(self) -> float:
        return float(self._get("vehicle", "default_speed_ms"))

    @property
    def retry_buffer_seconds(self) -> float:
        """How far past its arrival a refused vehicle's retry window opens."""
        return float(self._get("scheduling", "retry_buffer_seconds"))

    @property
    def late_arrival_threshold_s(self) -> float:
        """Drift a granted vehicle tolerates before cancelling its reservation."""
        return float(self._get("scheduling", "late_arrival_threshold"))

    @property
    def scheduling_policy(self) -> str:
        """Name of the scheduling policy to run. Validated against what exists."""
        return str(self._get("scheduling", "policy")).lower()

    @property
    def density_spawn_rates(self) -> Dict[str, float]:
        """
        Vehicles *per second* for each density level, keyed by lowercase name.

        Returned in seconds because that is what VehicleSpawner's Poisson
        process consumes; the file states the far more readable per-hour figure.
        """
        configured = self._section("scenario").get("densities") or {}
        rates = dict(_DEFAULT_DENSITIES)
        for name, value in configured.items():
            rates[str(name).lower()] = float(value)
        return {name: per_hour / 3600.0 for name, per_hour in rates.items()}

    @property
    def emergency_share(self) -> float:
        """
        Fraction of vehicles spawned as emergency traffic.

        Zero by default, so the headline comparison is unaffected by the feature
        existing. Emergency traffic only appears when a run asks for it.
        """
        return float(self._get("vehicle", "emergency_share"))

    @property
    def sumo_config_file(self) -> str:
        return str(self._get("sumo", "config_file"))

    @property
    def sumo_net_file(self) -> str:
        return str(self._get("sumo", "net_file"))

    @property
    def sumo_gui(self) -> bool:
        return bool(self._get("sumo", "gui"))

    @property
    def traffic_volume_csv(self) -> str:
        value = self._raw.get("traffic_volume_csv")
        return str(value) if value is not None else _DEFAULTS["traffic_volume_csv"]

    @property
    def network_section(self) -> Optional[Dict[str, Any]]:
        """The mock topology definition, or None to use the built-in ring."""
        value = self._raw.get("network")
        return value if isinstance(value, dict) else None

    # ------------------------------------------------------------------
    # Mutation used by command-line overrides
    # ------------------------------------------------------------------

    def override(self, **settings: Any) -> "SimulationConfig":
        """
        Return a copy with the given settings replaced, re-validated.

        Command-line flags override file settings, and an override can be just
        as wrong as a file entry — `--duration 0` has to fail the same way
        `duration_seconds: 0` does.

        An unrecognised key is an error rather than a no-op. Quietly dropping
        one produces the failure this class exists to prevent: the run uses the
        file value while the caller believes their override took effect, and the
        results are filed under settings that were never applied.

        Recognised keys are the names of the properties they replace:
        tick_rate, scenario_duration_s, scheduling_policy, sumo_gui,
        sumo_net_file, emergency_share.
        """
        unknown = sorted(set(settings) - set(_OVERRIDABLE))
        if unknown:
            known = ", ".join(sorted(_OVERRIDABLE))
            raise ConfigError(
                [f"cannot override '{name}'. Overridable: {known}" for name in unknown]
            )

        data = copy.deepcopy(self._raw)
        for name, value in settings.items():
            section, key = _OVERRIDABLE[name]
            data.setdefault(section, {})[key] = value

        return SimulationConfig(data, path=self._path)

    def __repr__(self) -> str:
        return (
            f"SimulationConfig(tick_rate={self.tick_rate}, "
            f"grid={self.tile_rows}x{self.tile_cols}@{self.tile_size_m}m, "
            f"duration={self.scenario_duration_s}s)"
        )
