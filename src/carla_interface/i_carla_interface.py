from __future__ import annotations
from abc import ABC, abstractmethod
from typing import List, Optional
from ..state.vehicle_state import VehicleState


class ICarlaInterface(ABC):
    """
    Abstract interface for all CARLA interactions.

    Two concrete implementations exist:
      - CarlaAdapter   : talks to a live CARLA server (Ubuntu/Windows only)
      - CarlaSimMock   : in-memory stub for unit testing on any OS (incl. macOS)

    All agent code depends only on this interface — never on CarlaAdapter directly.
    This satisfies the Dependency Inversion principle and makes the entire
    agent layer testable without a running simulator.
    """

    @abstractmethod
    def connect(self, host: str = "localhost", port: int = 2000) -> None:
        """Establish connection to the CARLA server."""

    @abstractmethod
    def disconnect(self) -> None:
        """Cleanly shut down the connection."""

    @abstractmethod
    def spawn_vehicle(self, blueprint_id: str, spawn_point_index: int) -> str:
        """Spawn a vehicle and return its vehicle_id."""

    @abstractmethod
    def destroy_vehicle(self, vehicle_id: str) -> None:
        """Remove a vehicle from the simulation."""

    @abstractmethod
    def set_speed(self, vehicle_id: str, speed: float) -> None:
        """Command a vehicle to travel at the given speed (m/s)."""

    @abstractmethod
    def set_waypoint(self, vehicle_id: str, waypoint_index: int) -> None:
        """Direct a vehicle toward a specific waypoint."""

    @abstractmethod
    def get_vehicle_state(self, vehicle_id: str) -> VehicleState:
        """Return the latest state snapshot for the given vehicle."""

    @abstractmethod
    def get_all_vehicle_states(self) -> List[VehicleState]:
        """Return state snapshots for every active vehicle."""

    @abstractmethod
    def get_simulation_time(self) -> float:
        """Return the current simulation timestamp in seconds."""

    @abstractmethod
    def tick(self) -> None:
        """Advance the simulation by one step (synchronous mode)."""
