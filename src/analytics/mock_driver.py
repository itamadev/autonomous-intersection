"""World-model strategy for runs with no road network."""
from __future__ import annotations

import math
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

# How far out a vehicle is placed when it begins approaching a junction.
# Matches ScenarioRunner's own default so a driver built without one still
# puts vehicles where the runner will ask them to request.
_DEFAULT_APPROACH_DISTANCE_M = 50.0

# Speed a mock vehicle is taken to cross the junction at. Only the crossing
# duration depends on it; the mock has no kinematics of its own.
_MOCK_CROSSING_SPEED_MS = 8.0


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
        approach_distance_m: float = _DEFAULT_APPROACH_DISTANCE_M,
    ) -> None:
        """
        Args:
            approach_distance_m: How far from a junction a vehicle is placed when
                                 it starts approaching one. Must be the distance
                                 the runner requests at: the mock has no motion,
                                 so where a vehicle is put is the only approach
                                 it ever gets.
        """
        self._network = network
        self._grid = tile_grid
        self._planner = planner
        self._approach_distance_m = approach_distance_m
        # Ticks each vehicle has spent inside the junction. A crossing that
        # takes one tick is not a crossing: the vehicle was in and out long
        # before the window it reserved, so the table was empty by the time
        # anyone else asked and no request could ever conflict.
        self._crossing_ticks: dict[str, int] = {}
        # Ticks each vehicle's reservation covers from its arrival onward, taken
        # from the trajectory it actually asked for. The crossing used to last a
        # constant derived from the grid and a hardcoded speed — 55 ticks — while
        # a reservation could be as short as 37, so a vehicle stood on expired
        # tiles for the difference and another could be granted the same space.
        self._reserved_windows: dict[str, int] = {}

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
        arrival_tick = self._planner.timestep_at(
            self.arrival_time(state, sim_time, distance_m, speed)
        )
        entry_tile, exit_tile = self._crossing_tiles(state)
        # Planned at the speed the caller computed, which is the speed the
        # request declares. Letting the planner fall back to state.speed timed
        # the tiles for a different crossing from the one being asked for.
        trajectory = self._planner.plan(
            state, arrival_tick, entry_tile, exit_tile, speed=speed
        )
        if trajectory:
            # How long the vehicle is entitled to the junction, counted from the
            # moment it may enter. after_agent_tick holds it inside for exactly
            # this, so it cannot still be standing on tiles that have expired.
            self._reserved_windows[vehicle_id] = max(
                1, max(pair.timestep for pair in trajectory) - arrival_tick
            )
        return trajectory

    def _crossing_tiles(self, state: VehicleState) -> tuple[int, int]:
        """
        Entry and exit tiles for the arm this vehicle is travelling on.

        Both used to be constants — corner (0,0) to the opposite corner — for
        every vehicle at every junction, so all four approaches reserved one
        diagonal and any two vehicles arriving together conflicted whatever
        their directions. A mock run measured a single-server queue rather than
        a tile reservation grid, and its denial rate could not be compared with
        a SUMO run's.

        Each direction gets the lane to the right of the centre line, as traffic
        driving on the right would: opposing through movements then run parallel
        and never share a tile, while crossing movements meet in the middle and
        conflict. That is the conflict structure of a real four-arm junction,
        which is the thing the protocol exists to resolve.
        """
        rows, cols = self._grid.rows, self._grid.cols
        far_r, near_r = rows // 2, max(0, rows // 2 - 1)
        far_c, near_c = cols // 2, max(0, cols // 2 - 1)

        # Bearings: 0 is north and increases clockwise, matching VehicleState.
        quadrant = int(((state.heading + 45.0) % 360.0) / 90.0) % 4
        if quadrant == 0:       # northbound, +y: row 0 is the southern edge
            return self._grid.tile_id(0, far_c), self._grid.tile_id(rows - 1, far_c)
        if quadrant == 1:       # eastbound, +x
            return self._grid.tile_id(near_r, 0), self._grid.tile_id(near_r, cols - 1)
        if quadrant == 2:       # southbound, -y
            return self._grid.tile_id(rows - 1, near_c), self._grid.tile_id(0, near_c)
        return self._grid.tile_id(far_r, cols - 1), self._grid.tile_id(far_r, 0)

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
            # Not before the slot opens. late_arrival_delta is sim_time minus
            # the confirmed arrival, which the agent refreshes every tick, so a
            # negative value means the reserved window has not started. Entering
            # regardless put the vehicle through the junction roughly 80 ticks
            # before the tiles it holds were its own.
            if state.late_arrival_delta < 0.0:
                return
            state.reservation_status = ReservationStatus.CLEARING
            state.road_id = _MOCK_JUNCTION_ROAD
            # Lateness comes off the crossing, because the reservation is timed
            # from the arrival and not from the entry. A vehicle held up by
            # traffic ahead enters within the late-arrival tolerance, and
            # counting a full window from that later moment left it standing on
            # tiles that had already expired — the thing this window exists to
            # prevent.
            self._crossing_ticks[vehicle_id] = self._planner.timestep_at(
                max(0.0, state.late_arrival_delta)
            )
            self._teleport_to(state, intersection_id)
        elif state.reservation_status == ReservationStatus.CLEARING:
            spent = self._crossing_ticks.get(vehicle_id, 0) + 1
            self._crossing_ticks[vehicle_id] = spent
            if spent >= self._crossing_duration_ticks(vehicle_id):
                state.road_id = _MOCK_OPEN_ROAD
                self._crossing_ticks.pop(vehicle_id, None)

    def reset(self) -> None:
        """Forget every crossing in progress before a new scenario."""
        self._crossing_ticks.clear()
        self._reserved_windows.clear()

    def forget(self, vehicle_id: str) -> None:
        """Drop one vehicle's crossing progress when it leaves the run."""
        self._crossing_ticks.pop(vehicle_id, None)
        self._reserved_windows.pop(vehicle_id, None)

    def _crossing_duration_ticks(self, vehicle_id: str) -> int:
        """
        Ticks this vehicle occupies the junction.

        Taken from the reservation it holds, so the space it physically occupies
        and the space it has been granted are the same thing. A constant derived
        from the grid and a fixed speed cannot be: a crossing planned at 13.7 m/s
        reserves 37 ticks, and holding the vehicle for 55 left it standing on
        tiles the manager had already freed — and could already have granted to
        somebody else, which the mock has no collision detection to catch.

        Falls back to the grid-derived figure for a vehicle that reached the
        junction without a trajectory ever being built for it.
        """
        window = self._reserved_windows.get(vehicle_id)
        if window is not None:
            return max(1, window)
        seconds = (self._grid.rows * self._grid.tile_size_m) / _MOCK_CROSSING_SPEED_MS
        return max(1, int(round(seconds / self._planner.tick_duration)))

    def after_clearance(
        self, vehicle_id: str, state: VehicleState, route: VehicleRoute
    ) -> None:
        """
        Put the vehicle on its approach to the next junction.

        An approach away from it, not on top of it. Teleporting to the junction
        centre — which is what this did — left distance_to_intersection at 0 for
        every junction after the first: no approach to brake down, an arrival
        time equal to now, and a grant confirmed for the same tick it was asked
        for. Measured over a mock run, 238 of 259 approaches were zero-distance,
        so most crossings in the mode CI and every `--mock` figure measure cost
        nothing at all.

        The offset places it exactly where a freshly spawned vehicle starts, so
        a second junction is approached the way the first one is.
        """
        state.road_id = _MOCK_OPEN_ROAD
        if route.completed:
            return

        target = self._node(route.current_intersection_id)
        if target is None:
            return
        state.x, state.y = target.world_x, target.world_y

        previous = self._node(
            route.sequence[route.current_index - 1]
            if route.current_index > 0 else None
        )
        if previous is None:
            return

        # Back along the road it arrived on, so the approach lies on the route.
        dx, dy = target.world_x - previous.world_x, target.world_y - previous.world_y
        span = math.hypot(dx, dy)
        if span == 0.0:
            return
        offset = min(self._approach_distance_m, span)
        state.x = target.world_x - dx / span * offset
        state.y = target.world_y - dy / span * offset

    def _node(self, intersection_id: Optional[str]):
        if not intersection_id:
            return None
        return self._network.topology.nodes.get(intersection_id)

    def _teleport_to(self, state: VehicleState, intersection_id: Optional[str]) -> None:
        node = self._node(intersection_id)
        if node is not None:
            state.x = node.world_x
            state.y = node.world_y
