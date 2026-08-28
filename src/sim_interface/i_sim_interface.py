from __future__ import annotations
from abc import ABC, abstractmethod
from typing import Any, List, Optional, Sequence, Tuple
from src.state.vehicle_state import VehicleState


class ISimInterface(ABC):
    """
    Abstract interface for all traffic-simulator interactions.

    Two concrete implementations exist:
      - SumoAdapter : drives a live SUMO process over TraCI
      - SimMock     : in-memory stub for unit testing on any OS

    All agent code depends only on this interface — never on SumoAdapter or
    the ``traci`` module directly. This satisfies the Dependency Inversion
    principle and keeps the entire agent layer testable without a simulator.

    The contract is deliberately simulator-agnostic: it speaks in vehicle ids,
    world coordinates (metres), speeds (m/s) and junction ids. Nothing in this
    interface exposes a SUMO type.
    """

    # ------------------------------------------------------------------
    # Connection
    # ------------------------------------------------------------------

    @abstractmethod
    def connect(self, **kwargs: Any) -> None:
        """
        Establish the connection to the simulator.

        Keyword arguments are implementation-specific (SumoAdapter accepts
        ``config_path`` and ``gui``; SimMock ignores everything). Declared as
        **kwargs so that every implementation accepts every call — a stricter
        signature would break Liskov substitutability between adapters.
        """

    @abstractmethod
    def disconnect(self) -> None:
        """Cleanly shut down the connection."""

    # ------------------------------------------------------------------
    # Vehicle management
    # ------------------------------------------------------------------

    @abstractmethod
    def spawn_vehicle(self, blueprint_id: str, spawn_point_index: int) -> str:
        """
        Spawn a vehicle and return its vehicle_id.

        Args:
            blueprint_id:      Vehicle type identifier (a SUMO vType id).
            spawn_point_index: Index of the approach direction to spawn on.
                               SumoAdapter maps this to one of the named routes
                               in routes.rou.xml.
        """

    @abstractmethod
    def destroy_vehicle(self, vehicle_id: str) -> None:
        """Remove a vehicle from the simulation. Must be a no-op if unknown."""

    @abstractmethod
    def set_speed(self, vehicle_id: str, speed: float) -> None:
        """Command a vehicle to travel at exactly the given speed (m/s)."""

    @abstractmethod
    def set_simulator_right_of_way(self, enabled: bool) -> None:
        """
        Choose who arbitrates junction entry: the simulator or the controller
        under test. Applies to vehicles spawned from this point on.

        Disabled for AIM runs — the whole premise is that the reservation
        protocol replaces right-of-way rules, so leaving them on would both mask
        the protocol's effect and add delays that are not AIM's.

        Enabled for fixed-signal baseline runs. A signalised junction in the
        real world still has right-of-way rules underneath the lights; without
        them the baseline would be an unrealistically unsafe strawman rather
        than a fair comparison.
        """

    @abstractmethod
    def release_speed_control(self, vehicle_id: str) -> None:
        """
        Hand speed control back to the simulator's own car-following model.

        Called when a vehicle is not executing a granted speed profile, so it
        does not hold a stale target speed while cruising between intersections.
        """

    # ------------------------------------------------------------------
    # State queries
    # ------------------------------------------------------------------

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
    def collision_count(self) -> int:
        """
        Number of vehicles involved in a collision during the last step.

        Zero collisions is the reservation protocol's core safety claim, so it
        has to be measured rather than assumed — the simulator's own right-of-way
        rules are disabled during an AIM run, and nothing but the protocol
        prevents two vehicles from occupying the same space.
        """

    # ------------------------------------------------------------------
    # Road-network queries (used by VehicleAgent and TrajectoryPlanner)
    # ------------------------------------------------------------------

    @abstractmethod
    def next_junction(self, vehicle_id: str) -> Optional[Tuple[str, float]]:
        """
        Return (junction_id, distance_metres) for the junction the vehicle is
        approaching along its route, or None if there is none ahead.

        Distance is measured along the road, not as the crow flies, so a
        vehicle on a road that merely passes near a junction is not a
        false positive.
        """

    @abstractmethod
    def junction_path(self, vehicle_id: str) -> Sequence[Tuple[float, float]]:
        """
        Return the world (x, y) points the vehicle will trace through the
        junction it is approaching — its path across the intersection.

        Returns an empty sequence when no junction is ahead. TrajectoryPlanner
        maps these points onto TileGrid tiles to build a reservation request.
        """

    # ------------------------------------------------------------------
    # Simulation stepping
    # ------------------------------------------------------------------

    def arrived_vehicle_ids(self) -> List[str]:
        """
        Vehicles the simulator removed on its own since the last step.

        Empty by default, which is correct for a simulator that never removes a
        vehicle behind the caller's back. Declared here rather than duck-typed
        off the concrete adapter: SumoDriver used to reach for this name with
        getattr, so any implementation that did not happen to define it returned
        nothing and every arrived vehicle stayed in the agent registry holding
        tiles for the rest of the run, with no diagnostic.
        """
        return []

    def abandoned_vehicle_ids(self) -> List[str]:
        """
        Vehicles this simulator added but is never going to place.

        Empty by default. A simulator that defers insertion while a lane is
        occupied has to say when it has given up, or the vehicle is held in
        every registry for the rest of the run: it never reaches the state
        cache, never completes a route, and never appears among the arrived.
        """
        return []

    @abstractmethod
    def tick(self) -> None:
        """Advance the simulation by one step (synchronous mode)."""
