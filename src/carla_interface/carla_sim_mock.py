from __future__ import annotations
from typing import Dict, List
from .i_carla_interface import ICarlaInterface
from ..state.vehicle_state import VehicleState, ReservationStatus


class CarlaSimMock(ICarlaInterface):
    """
    In-memory mock of the CARLA interface.

    Use this on macOS (or any machine without CARLA) to:
      - Unit test agents, policies, and the reservation protocol
      - Run CI pipelines without a simulator dependency
      - Develop and debug logic locally before deploying to Ubuntu/Windows

    All vehicle states are manually injectable via set_mock_state().
    """

    def __init__(self) -> None:
        self._states: Dict[str, VehicleState] = {}
        self._sim_time: float = 0.0
        self._tick_delta: float = 0.05      # seconds per tick
        self._connected: bool = False
        self._speed_commands: Dict[str, float] = {}
        self._waypoint_commands: Dict[str, int] = {}

    # ------------------------------------------------------------------
    # Connection (no-op)
    # ------------------------------------------------------------------

    def connect(self, host: str = "localhost", port: int = 2000) -> None:
        self._connected = True

    def disconnect(self) -> None:
        self._connected = False

    # ------------------------------------------------------------------
    # Vehicle management
    # ------------------------------------------------------------------

    def spawn_vehicle(self, blueprint_id: str, spawn_point_index: int) -> str:
        vehicle_id = f"mock_vehicle_{len(self._states)}"
        self._states[vehicle_id] = VehicleState(
            vehicle_id=vehicle_id,
            x=float(spawn_point_index * 10),
            y=0.0, z=0.0,
            speed=0.0,
            heading=0.0,
        )
        return vehicle_id

    def destroy_vehicle(self, vehicle_id: str) -> None:
        self._states.pop(vehicle_id, None)

    def set_speed(self, vehicle_id: str, speed: float) -> None:
        self._speed_commands[vehicle_id] = speed
        if vehicle_id in self._states:
            self._states[vehicle_id].speed = speed

    def set_waypoint(self, vehicle_id: str, waypoint_index: int) -> None:
        self._waypoint_commands[vehicle_id] = waypoint_index

    # ------------------------------------------------------------------
    # State queries
    # ------------------------------------------------------------------

    def get_vehicle_state(self, vehicle_id: str) -> VehicleState:
        if vehicle_id not in self._states:
            raise KeyError(f"No mock state registered for vehicle '{vehicle_id}'.")
        return self._states[vehicle_id]

    def get_all_vehicle_states(self) -> List[VehicleState]:
        return list(self._states.values())

    def get_simulation_time(self) -> float:
        return self._sim_time

    def tick(self) -> None:
        self._sim_time += self._tick_delta
        for state in self._states.values():
            state.tick += 1

    # ------------------------------------------------------------------
    # Test helpers
    # ------------------------------------------------------------------

    def set_mock_state(self, state: VehicleState) -> None:
        """Inject or overwrite a vehicle state — use in unit tests."""
        self._states[state.vehicle_id] = state

    def last_speed_command(self, vehicle_id: str) -> float | None:
        return self._speed_commands.get(vehicle_id)

    def last_waypoint_command(self, vehicle_id: str) -> int | None:
        return self._waypoint_commands.get(vehicle_id)
