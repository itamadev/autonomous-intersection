from __future__ import annotations
from typing import Dict, List, Optional, Sequence, Tuple
from .i_sim_interface import ISimInterface
from ..state.vehicle_state import VehicleState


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
    APPROACH_ENTRY_POINTS = (
        (-50.0,   0.0),   # 0: west  -> INT_01
        (150.0,   0.0),   # 1: east  -> INT_02
        (150.0, 100.0),   # 2: east  -> INT_03
        (-50.0, 100.0),   # 3: west  -> INT_04
        (0.0,   -50.0),   # 4: south -> INT_01
        (0.0,   150.0),   # 5: north -> INT_04
        (100.0, -50.0),   # 6: south -> INT_02
        (100.0, 150.0),   # 7: north -> INT_03
    )

    def spawn_vehicle(self, blueprint_id: str, spawn_point_index: int) -> str:
        vehicle_id = f"mock_vehicle_{self._spawn_counter}"
        self._spawn_counter += 1
        x, y = self.APPROACH_ENTRY_POINTS[
            spawn_point_index % len(self.APPROACH_ENTRY_POINTS)
        ]
        self._states[vehicle_id] = VehicleState(
            vehicle_id=vehicle_id,
            x=x, y=y, z=0.0,
            speed=0.0,
            heading=0.0,
            road_id="road_0",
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
