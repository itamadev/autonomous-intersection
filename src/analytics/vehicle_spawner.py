from __future__ import annotations
import random
from dataclasses import replace
from typing import TYPE_CHECKING, List, Optional, Tuple
from src.analytics.spawn_config import SpawnConfig
from src.protocol.vehicle_priority import VehiclePriority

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
        emergency_share: float = 0.0,
        emergency_blueprint_id: str = "emergency_vehicle",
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
            emergency_share: Fraction of vehicles spawned as emergency traffic,
                           0.0 to 1.0. Defaults to none, so a run that does not
                           ask for emergency vehicles is unaffected by their
                           existence.
            emergency_blueprint_id: Vehicle type used for emergency spawns.
        """
        if not 0.0 <= emergency_share <= 1.0:
            raise ValueError(
                f"emergency_share must be between 0 and 1, got {emergency_share}."
            )
        self._rate = spawn_rate
        self._sim = sim
        self._configs = spawn_configs or list(self.DEFAULT_SPAWN_CONFIGS)
        self._rng = random.Random(seed)
        self._next_spawn_time: float = start_time + self._draw_next_interval()
        self._config_index: int = 0
        self._spawned_count: int = 0
        self._emergency_share = emergency_share
        self._emergency_blueprint_id = emergency_blueprint_id

    def reset(
        self,
        spawn_rate: float,
        seed: Optional[int] = None,
        start_time: float = 0.0,
        emergency_share: Optional[float] = None,
        emergency_blueprint_id: Optional[str] = None,
    ) -> None:
        """
        Reset for a new scenario run with a different density.

        Args:
            spawn_rate: New vehicles-per-second rate.
            seed:       Optional new RNG seed. Keeps existing seed if None.
            start_time: Simulation time the new scenario begins at.
            emergency_share: New emergency fraction. Keeps the current one if
                        None, so a sweep that never mentions emergency traffic
                        cannot silently switch it off between scenarios.
            emergency_blueprint_id: New emergency vehicle type, or None to keep.

        start_time is required for correctness, not convenience. check_spawn()
        compares against the absolute simulation clock, which keeps running
        across scenarios in a shared simulator process. Seeding the timer with a
        bare interval leaves it in the past on every scenario after the first,
        so a vehicle spawns immediately on tick 0 and the first drawn interval
        is skipped — the arrival sequence then differs between runs that are
        supposed to be identical.
        """
        if emergency_share is not None and not 0.0 <= emergency_share <= 1.0:
            raise ValueError(
                f"emergency_share must be between 0 and 1, got {emergency_share}."
            )
        self._rate = spawn_rate
        if seed is not None:
            self._rng = random.Random(seed)
        if emergency_share is not None:
            self._emergency_share = emergency_share
        if emergency_blueprint_id is not None:
            self._emergency_blueprint_id = emergency_blueprint_id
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

        config = self._maybe_promote_to_emergency(
            self._configs[self._config_index % len(self._configs)]
        )

        # The timer moves on whether or not the simulator accepts the vehicle,
        # and the approach only advances if it does. Advancing the timer last
        # left it in the past after a refused insertion, so the spawner retried
        # every tick for the rest of the run — 32 attempts in 20 seconds — and
        # advancing the approach first meant a refusal consumed a direction, so
        # the surviving arrivals were no longer evenly spread over the arms.
        #
        # Advanced from the time the spawn was due, not from the time it was
        # noticed. Rebasing on sim_time threw away the overshoot — up to a tick
        # each time — so arrivals came in slightly under the configured rate and
        # the gaps were no longer exponentially distributed.
        self._next_spawn_time += self._draw_next_interval()

        vehicle_id = self._sim.spawn_vehicle(
            blueprint_id=config.blueprint_id,
            spawn_point_index=config.spawn_point_index,
        )
        self._config_index += 1
        self._spawned_count += 1
        return vehicle_id, config

    def _maybe_promote_to_emergency(self, config: SpawnConfig) -> SpawnConfig:
        """
        Turn this spawn into emergency traffic with probability emergency_share.

        Drawn from the spawner's own seeded RNG so a run stays reproducible: the
        same seed yields the same vehicles with the same priorities.
        """
        if self._emergency_share <= 0.0:
            return config
        if self._rng.random() >= self._emergency_share:
            return config
        return replace(
            config,
            blueprint_id=self._emergency_blueprint_id,
            priority=VehiclePriority.EMERGENCY,
        )

    @property
    def spawned_count(self) -> int:
        """Total vehicles spawned in the current scenario run."""
        return self._spawned_count

    def _draw_next_interval(self) -> float:
        """Draw inter-arrival time from Exp(rate). Returns seconds until next spawn."""
        if self._rate <= 0:
            return float("inf")
        return self._rng.expovariate(self._rate)
