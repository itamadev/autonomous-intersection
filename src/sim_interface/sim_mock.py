from __future__ import annotations
from typing import Dict, List, Optional, Sequence, Tuple
from src.sim_interface.i_sim_interface import ISimInterface
from src.state.vehicle_state import VehicleState


class SimMock(ISimInterface):
    """
    In-memory mock of the simulator interface.

    Use this to:
      - Unit test agents, policies, and the reservation protocol
      - Run CI pipelines without a simulator dependency
      - Develop and debug logic locally before running against live SUMO

    All vehicle states are manually injectable via set_mock_state(), and every
    command issued by the agent layer is recorded so tests can assert on it.

    SimMock is fully substitutable for SumoAdapter (Liskov): any code written
    against ISimInterface behaves identically with either.
    """

    def __init__(self) -> None:
        self._states: Dict[str, VehicleState] = {}
        self._sim_time: float = 0.0
        self._tick_delta: float = 0.05      # seconds per tick
        self._connected: bool = False
        self._speed_commands: Dict[str, float] = {}
        self._released: List[str] = []
        self._next_junctions: Dict[str, Tuple[str, float]] = {}
        self._junction_paths: Dict[str, Sequence[Tuple[float, float]]] = {}
        self._collisions: int = 0
        self._spawn_counter: int = 0
        self.simulator_right_of_way: bool = False

    # ------------------------------------------------------------------
    # Connection (no-op)
    # ------------------------------------------------------------------

    def connect(self, **kwargs) -> None:
        self._connected = True

    def disconnect(self) -> None:
        self._connected = False

    # ------------------------------------------------------------------
    # Vehicle management
    # ------------------------------------------------------------------

    # Entry point of each approach, in the order VehicleSpawner cycles them.
    #
    # These are the same coordinates VehicleSpawner uses to compute a vehicle's
    # route, and the same directions SumoAdapter maps each index onto in
    # routes.rou.xml. A vehicle placed anywhere else would be routed from one
    # intersection while standing next to another, and would never come within
    # approach distance of the junction it is supposed to be negotiating for.
    # (x, y, bearing, road_id) per approach, in the order VehicleSpawner cycles
    # them. Coordinates match VehicleSpawner's routing points, bearings and road
    # ids match the SUMO network's edges, so index N describes the same physical
    # approach in the mock as in a live run.
    #
    # Bearing and road id are not decoration. A controller that greens one
    # direction at a time reads the bearing; reporting a single constant for
    # every vehicle collapses such a controller onto one phase and makes a mock
    # run measure something the live run never does.
    APPROACH_ENTRY_POINTS = (
        (-50.0,   0.0,  90.0, "W1_INT_01"),   # 0: from west,  heading east
        (150.0,   0.0, 270.0, "E2_INT_02"),   # 1: from east,  heading west
        (150.0, 100.0, 270.0, "E3_INT_03"),   # 2: from east,  heading west
        (-50.0, 100.0,  90.0, "W4_INT_04"),   # 3: from west,  heading east
        (0.0,   -50.0,   0.0, "S1_INT_01"),   # 4: from south, heading north
        (0.0,   150.0, 180.0, "N4_INT_04"),   # 5: from north, heading south
        (100.0, -50.0,   0.0, "S2_INT_02"),   # 6: from south, heading north
        (100.0, 150.0, 180.0, "N3_INT_03"),   # 7: from north, heading south
    )

    def spawn_vehicle(self, blueprint_id: str, spawn_point_index: int) -> str:
        vehicle_id = f"mock_vehicle_{self._spawn_counter}"
        self._spawn_counter += 1
        x, y, bearing, road_id = self.APPROACH_ENTRY_POINTS[
            spawn_point_index % len(self.APPROACH_ENTRY_POINTS)
        ]
        self._states[vehicle_id] = VehicleState(
            vehicle_id=vehicle_id,
            x=x, y=y, z=0.0,
            speed=0.0,
            heading=bearing,
            road_id=road_id,
        )
        return vehicle_id

    def destroy_vehicle(self, vehicle_id: str) -> None:
        self._states.pop(vehicle_id, None)

    def set_speed(self, vehicle_id: str, speed: float) -> None:
        self._speed_commands[vehicle_id] = speed
        if vehicle_id in self._states:
            self._states[vehicle_id].speed = speed

    def set_simulator_right_of_way(self, enabled: bool) -> None:
        self.simulator_right_of_way = enabled

    def release_speed_control(self, vehicle_id: str) -> None:
        self._released.append(vehicle_id)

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

    def collision_count(self) -> int:
        """Zero unless a test stages one — mock vehicles have no physical extent."""
        return self._collisions

    # ------------------------------------------------------------------
    # Road-network queries
    # ------------------------------------------------------------------

    def next_junction(self, vehicle_id: str) -> Optional[Tuple[str, float]]:
        return self._next_junctions.get(vehicle_id)

    def junction_path(self, vehicle_id: str) -> Sequence[Tuple[float, float]]:
        return self._junction_paths.get(vehicle_id, ())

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

    def set_next_junction(
        self, vehicle_id: str, junction_id: str, distance_m: float
    ) -> None:
        """Stage the junction next_junction() should report for a vehicle."""
        self._next_junctions[vehicle_id] = (junction_id, distance_m)

    def clear_next_junction(self, vehicle_id: str) -> None:
        """Make next_junction() report 'no junction ahead' for a vehicle."""
        self._next_junctions.pop(vehicle_id, None)

    def set_junction_path(
        self, vehicle_id: str, points: Sequence[Tuple[float, float]]
    ) -> None:
        """Stage the path junction_path() should report for a vehicle."""
        self._junction_paths[vehicle_id] = points

    def set_collision_count(self, count: int) -> None:
        """Stage a collision count for tests that assert on the safety KPI."""
        self._collisions = count

    def last_speed_command(self, vehicle_id: str) -> Optional[float]:
        return self._speed_commands.get(vehicle_id)

    def speed_control_released(self, vehicle_id: str) -> bool:
        return vehicle_id in self._released
