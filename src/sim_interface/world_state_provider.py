from __future__ import annotations
from typing import Dict, List
from src.sim_interface.i_sim_interface import ISimInterface
from src.state.vehicle_state import VehicleState


class WorldStateProvider:
    """
    Fetches and caches a snapshot of all vehicle states each tick.

    Agents read from here instead of querying the simulator directly, which
    keeps them decoupled from the interface and guarantees that every agent
    sees the same world within a single tick.

    A VehicleState carries two kinds of field, and refresh() treats them
    differently:

      * Observed  — position, speed, heading, road. Owned by the simulator and
        overwritten every tick.
      * Protocol  — reservation status, request id, target intersection, late
        arrival delta. Owned by the AIM protocol and meaningless to the
        simulator, so it must survive a refresh.

    Carrying the protocol fields across is what makes the two adapters
    interchangeable. SimMock hands back the same mutable objects each tick and
    would preserve them by accident; SumoAdapter builds a fresh snapshot from
    TraCI every tick and would otherwise silently reset every vehicle to IDLE,
    making each one re-request a reservation it already held.
    """

    def __init__(self, sim: ISimInterface) -> None:
        self._sim = sim
        self._cache: Dict[str, VehicleState] = {}

    def refresh(self) -> None:
        """Pull fresh state from the simulator. Call once per tick before agents run."""
        states = self._sim.get_all_vehicle_states()
        previous = self._cache
        for state in states:
            known = previous.get(state.vehicle_id)
            if known is not None and known is not state:
                self._carry_protocol_state(known, state)
        self._cache = {s.vehicle_id: s for s in states}

    @staticmethod
    def _carry_protocol_state(source: VehicleState, target: VehicleState) -> None:
        """Copy the protocol-owned fields from last tick's state onto this tick's."""
        target.reservation_status = source.reservation_status
        target.current_request_id = source.current_request_id
        target.target_intersection_id = source.target_intersection_id
        target.late_arrival_delta = source.late_arrival_delta

    def get(self, vehicle_id: str) -> VehicleState:
        if vehicle_id not in self._cache:
            raise KeyError(f"No state cached for vehicle '{vehicle_id}'.")
        return self._cache[vehicle_id]

    def all(self) -> List[VehicleState]:
        return list(self._cache.values())

    def simulation_time(self) -> float:
        return self._sim.get_simulation_time()
