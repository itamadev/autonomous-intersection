from __future__ import annotations
from typing import Dict, List
from .i_carla_interface import ICarlaInterface
from ..state.vehicle_state import VehicleState


class WorldStateProvider:
    """
    Fetches and caches a snapshot of all vehicle states each tick.
    Agents call this instead of querying CARLA directly — keeping
    them decoupled from the interface and ensuring consistency
    (all agents see the same snapshot within a single tick).
    """

    def __init__(self, carla: ICarlaInterface) -> None:
        self._carla = carla
        self._cache: Dict[str, VehicleState] = {}

    def refresh(self) -> None:
        """Pull fresh state from CARLA. Call once per tick before agents run."""
        states = self._carla.get_all_vehicle_states()
        self._cache = {s.vehicle_id: s for s in states}

    def get(self, vehicle_id: str) -> VehicleState:
        if vehicle_id not in self._cache:
            raise KeyError(f"No state cached for vehicle '{vehicle_id}'.")
        return self._cache[vehicle_id]

    def all(self) -> List[VehicleState]:
        return list(self._cache.values())

    def simulation_time(self) -> float:
        return self._carla.get_simulation_time()
