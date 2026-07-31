from __future__ import annotations

from abc import ABC, abstractmethod
from typing import List, Optional

from ..agents.vehicle.trajectory_planner import TrajectoryPlanner
from ..network.intersection_network import IntersectionNetwork, VehicleRoute
from ..sim_interface.i_sim_interface import ISimInterface
from ..state.tile_grid import TileGrid, TileTimePair
from ..state.vehicle_state import VehicleState, ReservationStatus

_DEFAULT_VEHICLE_LENGTH_M = 4.5
_DEFAULT_VEHICLE_WIDTH_M = 2.0

# Road id given to a mock vehicle while it is inside a junction. The leading
# colon is SUMO's marker for a junction-internal road, so VehicleAgent's
# clearance logic reads a mock run exactly as it reads a live one.
_MOCK_JUNCTION_ROAD = ":MOCK_JUNCTION_0_0"
_MOCK_OPEN_ROAD = "road_0"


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


class SumoDriver(ISimulationDriver):
    """
    Drives a scenario against live SUMO geometry.

    Every answer comes from the simulator: approach distance is measured along
    the road, the crossing path is the real turning curve through the junction,
    and junction entry and exit are the simulator's own transitions on and off
    its internal roads. Nothing here is estimated.
    """

    def __init__(
        self,
        sim: ISimInterface,
        network: IntersectionNetwork,
        tile_grid: TileGrid,
        planner: TrajectoryPlanner,
    ) -> None:
        self._sim = sim
        self._network = network
        self._grid = tile_grid
        self._planner = planner

    def distance_to_intersection(
        self, vehicle_id: str, state: VehicleState, intersection_id: str
    ) -> Optional[float]:
        ahead = self._sim.next_junction(vehicle_id)
        if ahead is None:
            return None
        junction_id, distance_m = ahead
        # A vehicle whose route says INT_02 but which is physically approaching
        # INT_01 must not reserve tiles at INT_02.
        if junction_id != intersection_id:
            return None
        return distance_m

    def build_trajectory(
        self,
        vehicle_id: str,
        state: VehicleState,
        intersection_id: str,
        sim_time: float,
        distance_m: float,
        speed: float,
    ) -> List[TileTimePair]:
        path = self._sim.junction_path(vehicle_id)
        if not path:
            return []

        node = self._network.topology.nodes.get(intersection_id)
        if node is None:
            return []

        return self._planner.plan_from_path(
            path=path,
            centre_x=node.world_x,
            centre_y=node.world_y,
            arrival_time=self.arrival_time(state, sim_time, distance_m, speed),
            speed=speed,
            vehicle_length=_DEFAULT_VEHICLE_LENGTH_M,
            vehicle_width=_DEFAULT_VEHICLE_WIDTH_M,
        )

    def arrival_time(
        self, state: VehicleState, sim_time: float, distance_m: float, speed: float
    ) -> float:
        return sim_time + self._planner.time_to_cover(
            distance_m=distance_m,
            current_speed=state.speed,
            cruise_speed=speed,
        )

    def after_agent_tick(
        self, vehicle_id: str, state: VehicleState, intersection_id: Optional[str]
    ) -> None:
        """
        Hand a granted vehicle over to its clearance watch once SUMO reports it
        inside the junction. The vehicle's real position drives the transition,
        so a vehicle that is granted but still approaching stays GRANTED and
        keeps following its speed profile.
        """
        if (
            state.reservation_status == ReservationStatus.GRANTED
            and state.is_in_junction
        ):
            state.reservation_status = ReservationStatus.CLEARING

    def after_clearance(
        self, vehicle_id: str, state: VehicleState, route: VehicleRoute
    ) -> None:
        """Nothing to do — SUMO already moved the vehicle onto the next road."""

    def vanished_vehicle_ids(self) -> List[str]:
        arrived = getattr(self._sim, "arrived_vehicle_ids", None)
        return list(arrived()) if callable(arrived) else []


class MockDriver(ISimulationDriver):
    """
    Drives a scenario with no road network, for SimMock runs and unit tests.

    Distance is straight-line to the intersection centre and the crossing path
    is a straight tile-to-tile line. Junction entry and exit are synthesised by
    writing the same road-id markers SUMO would produce, so VehicleAgent runs
    through its real clearance logic rather than a test-only shortcut, and a
    mock run exercises the same FSM transitions a live run does.
    """

    def __init__(
        self,
        network: IntersectionNetwork,
        tile_grid: TileGrid,
        planner: TrajectoryPlanner,
    ) -> None:
        self._network = network
        self._grid = tile_grid
        self._planner = planner

    def distance_to_intersection(
        self, vehicle_id: str, state: VehicleState, intersection_id: str
    ) -> Optional[float]:
        node = self._network.topology.nodes.get(intersection_id)
        if node is None:
            return None
        return ((state.x - node.world_x) ** 2 + (state.y - node.world_y) ** 2) ** 0.5

    def build_trajectory(
        self,
        vehicle_id: str,
        state: VehicleState,
        intersection_id: str,
        sim_time: float,
        distance_m: float,
        speed: float,
    ) -> List[TileTimePair]:
        arrival_tick = self._planner.arrival_timestep(sim_time, distance_m, speed)
        entry_tile = self._grid.tile_id(0, 0)
        exit_tile = self._grid.tile_id(self._grid.rows - 1, self._grid.cols - 1)
        return self._planner.plan(state, arrival_tick, entry_tile, exit_tile)

    def arrival_time(
        self, state: VehicleState, sim_time: float, distance_m: float, speed: float
    ) -> float:
        return sim_time + self._planner.time_to_cover(
            distance_m=distance_m,
            current_speed=state.speed,
            cruise_speed=speed,
        )

    def after_agent_tick(
        self, vehicle_id: str, state: VehicleState, intersection_id: Optional[str]
    ) -> None:
        """
        Walk the vehicle through the junction one tick at a time:
        GRANTED -> inside the junction -> back out onto open road.
        """
        if state.reservation_status == ReservationStatus.GRANTED:
            state.reservation_status = ReservationStatus.CLEARING
            state.road_id = _MOCK_JUNCTION_ROAD
            self._teleport_to(state, intersection_id)
        elif state.reservation_status == ReservationStatus.CLEARING:
            state.road_id = _MOCK_OPEN_ROAD

    def after_clearance(
        self, vehicle_id: str, state: VehicleState, route: VehicleRoute
    ) -> None:
        """Place the vehicle at its next intersection so the approach check fires."""
        state.road_id = _MOCK_OPEN_ROAD
        if not route.completed:
            self._teleport_to(state, route.current_intersection_id)

    def _teleport_to(self, state: VehicleState, intersection_id: Optional[str]) -> None:
        if not intersection_id:
            return
        node = self._network.topology.nodes.get(intersection_id)
        if node is not None:
            state.x = node.world_x
            state.y = node.world_y
