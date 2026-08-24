"""World-model strategy for runs with no road network."""
from __future__ import annotations

from typing import List, Optional

from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
from src.analytics.simulation_driver import ISimulationDriver
from src.network.intersection_network import IntersectionNetwork
from src.network.vehicle_route import VehicleRoute
from src.state.tile_grid import TileGrid
from src.state.tile_time_pair import TileTimePair
from src.state.reservation_status import ReservationStatus
from src.state.vehicle_state import VehicleState

# Road id given to a mock vehicle while it is inside a junction. The leading
# colon is SUMO's marker for a junction-internal road, so VehicleAgent's
# clearance logic reads a mock run exactly as it reads a live one.
_MOCK_JUNCTION_ROAD = ":MOCK_JUNCTION_0_0"
_MOCK_OPEN_ROAD = "road_0"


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

    @property
    def planner(self) -> TrajectoryPlanner:
        return self._planner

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
        # From the same prediction arrival_time() returns, not a second one.
        # The tiles were timed at constant speed while the grant confirmed an
        # acceleration-aware arrival, so a vehicle starting from rest 50 m out
        # reserved tiles 30 ticks (1.5 s) before it could reach them: the
        # reservation expired ahead of the arrival the same request confirmed.
        arrival_tick = int(
            self.arrival_time(state, sim_time, distance_m, speed)
            / self._planner.tick_duration
        )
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
