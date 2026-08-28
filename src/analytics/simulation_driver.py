from __future__ import annotations

from abc import ABC, abstractmethod
from typing import List, Optional

from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
from src.network.vehicle_route import VehicleRoute
from src.state.tile_time_pair import TileTimePair
from src.state.vehicle_state import VehicleState


class ISimulationDriver(ABC):
    """
    Strategy for the parts of a scenario that depend on the world model.

    ScenarioRunner owns the experiment (spawn, tick order, metrics) and is
    identical for every backend. What differs is how the world answers three
    questions, which is exactly what this interface isolates:

      1. How far is the vehicle from the intersection it is approaching?
      2. What path will it take through that intersection?
      3. How does a vehicle physically progress into and out of a junction?

    Live SUMO answers all three from the road network. The mock has no road
    network, so MockDriver supplies the same answers synthetically. Adding a
    third backend means adding an implementation here and changing nothing in
    ScenarioRunner (Open/Closed).
    """

    @property
    @abstractmethod
    def planner(self) -> TrajectoryPlanner:
        """
        The TrajectoryPlanner this driver builds trajectories with.

        Exposed so the runner uses this one rather than constructing its own.
        The planner fixes the tick duration that trajectory timesteps are
        expressed in, and the runner converts simulation time to the timestep it
        passes to release_expired(). Two planners built from separately-derived
        numbers would put reservations and their expiry on different time bases,
        and reservations would be freed early or late with nothing to show why.
        """

    @abstractmethod
    def distance_to_intersection(
        self, vehicle_id: str, state: VehicleState, intersection_id: str
    ) -> Optional[float]:
        """
        Metres from the vehicle to the given intersection along its path,
        or None if it is not currently approaching that intersection.
        """

    @abstractmethod
    def build_trajectory(
        self,
        vehicle_id: str,
        state: VehicleState,
        intersection_id: str,
        sim_time: float,
        distance_m: float,
        speed: float,
    ) -> List[TileTimePair]:
        """Tile-time pairs the vehicle will occupy crossing the intersection."""

    @abstractmethod
    def arrival_time(
        self, state: VehicleState, sim_time: float, distance_m: float, speed: float
    ) -> float:
        """
        Simulation time at which the vehicle will reach the intersection.

        The request and its trajectory must be built from the same prediction,
        or the vehicle reserves one moment in time and is judged against another.
        """

    @abstractmethod
    def after_agent_tick(
        self, vehicle_id: str, state: VehicleState, intersection_id: Optional[str]
    ) -> None:
        """Advance the vehicle's junction-occupancy state for this tick."""

    @abstractmethod
    def after_clearance(
        self, vehicle_id: str, state: VehicleState, route: VehicleRoute
    ) -> None:
        """React to a vehicle having cleared an intersection."""

    def vanished_vehicle_ids(self) -> List[str]:
        """
        Vehicles the simulator removed on its own (e.g. reached their
        destination). The runner must deregister them, since no clearance
        event will ever arrive for them. Empty by default.
        """
        return []

    def reset(self) -> None:      # noqa: B027 - optional hook, not abstract
        """
        Discard any per-vehicle state before a new scenario.

        A no-op by default, since a driver that reads everything from the
        simulator carries nothing of its own. One that tracks progress must
        implement it: the runner destroys every vehicle between scenarios, and
        anything still mid-crossing left an entry that nothing would ever remove
        — a leak that grew for the whole process across a 24-run sweep.
        """

    def forget(self, vehicle_id: str) -> None:   # noqa: B027 - optional hook
        """
        Discard whatever is remembered about one vehicle, on despawn.

        A no-op by default. The counterpart to reset() for a single vehicle, so
        a long run does not accumulate the vehicles it has already finished with.
        """
