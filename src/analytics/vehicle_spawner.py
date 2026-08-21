from __future__ import annotations
import random
from typing import TYPE_CHECKING, List, Optional, Tuple
from src.analytics.spawn_config import SpawnConfig

if TYPE_CHECKING:
    from src.sim_interface.i_sim_interface import ISimInterface




class VehicleSpawner:
    """
    Controls vehicle entry into the simulation using a Poisson arrival process.

    Spawn timing: inter-arrival intervals drawn from Exp(rate) via
    random.expovariate(rate), modelling real traffic arrivals correctly.
    No external dependencies — stdlib random only.

    Spawn configurations are selected round-robin to distribute vehicles
    across all approach directions.

    Call check_spawn(sim_time) once per tick. It returns (vehicle_id, SpawnConfig)
    if the Poisson timer fires, otherwise None. The caller is responsible for
    creating the VehicleAgent and registering the route with IntersectionNetwork.
    """

    # 8 approach directions for the 4-intersection ring topology.
    # Coordinates chosen so nearest_intersection() maps them correctly:
    # spawn at -50m or +150m from the 0-100m ring; destination at the other end.
    # This gives 1-hop routes across one intersection pair each.
    DEFAULT_SPAWN_CONFIGS: List[SpawnConfig] = [
        SpawnConfig(-50.0,   0.0,  150.0,   0.0, 0),   # → INT_01 → INT_02
        SpawnConfig(150.0,   0.0,  -50.0,   0.0, 1),   # → INT_02 → INT_01
        SpawnConfig(150.0, 100.0,  -50.0, 100.0, 2),   # → INT_03 → INT_04
        SpawnConfig(-50.0, 100.0,  150.0, 100.0, 3),   # → INT_04 → INT_03
        SpawnConfig(  0.0, -50.0,    0.0, 150.0, 4),   # → INT_01 → INT_04
        SpawnConfig(  0.0, 150.0,    0.0,  -50.0, 5),  # → INT_04 → INT_01
        SpawnConfig(100.0, -50.0,  100.0, 150.0, 6),   # → INT_02 → INT_03
        SpawnConfig(100.0, 150.0,  100.0,  -50.0, 7),  # → INT_03 → INT_02
    ]

    def __init__(
        self,
        spawn_rate: float,
        sim: "ISimInterface",
        spawn_configs: Optional[List[SpawnConfig]] = None,
        seed: Optional[int] = None,
        start_time: float = 0.0,
    ) -> None:
        """
        Args:
            spawn_rate:    Vehicles per second (e.g. 200/3600 for LIGHT density).
            sim:           Interface used to call spawn_vehicle().
            spawn_configs: Override list of spawn configurations. Defaults to
                           DEFAULT_SPAWN_CONFIGS (8-direction ring topology).
            seed:          Optional RNG seed for reproducibility across runs.
            start_time:    Simulation time this scenario begins at. Spawn times
                           are absolute, so the epoch has to be stated.
        """
        self._rate = spawn_rate
        self._sim = sim
        self._configs = spawn_configs or list(self.DEFAULT_SPAWN_CONFIGS)
        self._rng = random.Random(seed)
        self._next_spawn_time: float = start_time + self._draw_next_interval()
        self._config_index: int = 0
        self._spawned_count: int = 0

    def reset(
        self,
        spawn_rate: float,
        seed: Optional[int] = None,
        start_time: float = 0.0,
    ) -> None:
        """
        Reset for a new scenario run with a different density.

        Args:
            spawn_rate: New vehicles-per-second rate.
            seed:       Optional new RNG seed. Keeps existing seed if None.
            start_time: Simulation time the new scenario begins at.

        start_time is required for correctness, not convenience. check_spawn()
        compares against the absolute simulation clock, which keeps running
        across scenarios in a shared simulator process. Seeding the timer with a
        bare interval leaves it in the past on every scenario after the first,
        so a vehicle spawns immediately on tick 0 and the first drawn interval
        is skipped — the arrival sequence then differs between runs that are
        supposed to be identical.
        """
        self._rate = spawn_rate
        if seed is not None:
            self._rng = random.Random(seed)
        self._next_spawn_time = start_time + self._draw_next_interval()
        self._config_index = 0
        self._spawned_count = 0

    def check_spawn(self, sim_time: float) -> Optional[Tuple[str, SpawnConfig]]:
        """
        Check whether a vehicle should spawn at sim_time.

        Returns (vehicle_id, SpawnConfig) if the Poisson timer has elapsed,
        or None if not yet time for a new vehicle.

        After receiving a (vehicle_id, SpawnConfig):
          1. Create a VehicleAgent for the vehicle_id
          2. Call network.register_vehicle_route() with SpawnConfig coordinates
        """
        if sim_time < self._next_spawn_time:
            return None

        config = self._configs[self._config_index % len(self._configs)]
        self._config_index += 1

        vehicle_id = self._sim.spawn_vehicle(
            blueprint_id=config.blueprint_id,
            spawn_point_index=config.spawn_point_index,
        )
        self._spawned_count += 1
        self._next_spawn_time = sim_time + self._draw_next_interval()
        return vehicle_id, config

    @property
    def spawned_count(self) -> int:
        """Total vehicles spawned in the current scenario run."""
        return self._spawned_count

    def _draw_next_interval(self) -> float:
        """Draw inter-arrival time from Exp(rate). Returns seconds until next spawn."""
        if self._rate <= 0:
            return float("inf")
        return self._rng.expovariate(self._rate)
