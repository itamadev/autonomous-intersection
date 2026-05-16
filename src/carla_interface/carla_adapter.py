from __future__ import annotations
from typing import List

from .i_carla_interface import ICarlaInterface
from ..state.vehicle_state import VehicleState, ReservationStatus

# NOTE: carla is only available on Ubuntu / Windows.
# This adapter will raise ImportError on macOS — use CarlaSimMock for local dev.
try:
    import carla  # type: ignore
    CARLA_AVAILABLE = True
except ImportError:
    CARLA_AVAILABLE = False


class CarlaAdapter(ICarlaInterface):
    """
    Concrete CARLA implementation.
    Requires a running CARLA server (./CarlaUE4.sh or CarlaUE4.exe).

    Usage:
        adapter = CarlaAdapter()
        adapter.connect(host="localhost", port=2000)
    """

    def __init__(self) -> None:
        if not CARLA_AVAILABLE:
            raise RuntimeError(
                "CARLA Python package not found. "
                "Run on Ubuntu/Windows with CARLA installed, "
                "or use CarlaSimMock for local development."
            )
        self._client: "carla.Client | None" = None
        self._world: "carla.World | None" = None
        self._actors: dict[str, "carla.Vehicle"] = {}
        self._sim_time: float = 0.0

    # ------------------------------------------------------------------
    # Connection
    # ------------------------------------------------------------------

    def connect(self, host: str = "localhost", port: int = 2000) -> None:
        self._client = carla.Client(host, port)
        self._client.set_timeout(10.0)
        self._world = self._client.get_world()
        # Switch to synchronous mode for deterministic ticks
        settings = self._world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = 0.05  # 20 ticks/second
        self._world.apply_settings(settings)
        print(f"[CarlaAdapter] Connected to CARLA at {host}:{port}")

    def disconnect(self) -> None:
        if self._world:
            settings = self._world.get_settings()
            settings.synchronous_mode = False
            self._world.apply_settings(settings)
        self._client = None
        self._world = None
        print("[CarlaAdapter] Disconnected.")

    # ------------------------------------------------------------------
    # Vehicle management
    # ------------------------------------------------------------------

    def spawn_vehicle(self, blueprint_id: str, spawn_point_index: int) -> str:
        # TODO: implement blueprint lookup and spawn logic
        # blueprint = self._world.get_blueprint_library().find(blueprint_id)
        # spawn_point = self._world.get_map().get_spawn_points()[spawn_point_index]
        # actor = self._world.spawn_actor(blueprint, spawn_point)
        # self._actors[str(actor.id)] = actor
        # return str(actor.id)
        raise NotImplementedError("spawn_vehicle not yet implemented.")

    def destroy_vehicle(self, vehicle_id: str) -> None:
        # TODO: actor.destroy()
        raise NotImplementedError("destroy_vehicle not yet implemented.")

    def set_speed(self, vehicle_id: str, speed: float) -> None:
        # TODO: apply vehicle control to match target speed
        raise NotImplementedError("set_speed not yet implemented.")

    def set_waypoint(self, vehicle_id: str, waypoint_index: int) -> None:
        # TODO: use CARLA waypoint API to set navigation target
        raise NotImplementedError("set_waypoint not yet implemented.")

    # ------------------------------------------------------------------
    # State queries
    # ------------------------------------------------------------------

    def get_vehicle_state(self, vehicle_id: str) -> VehicleState:
        # TODO: read actor transform and velocity from CARLA world
        raise NotImplementedError("get_vehicle_state not yet implemented.")

    def get_all_vehicle_states(self) -> List[VehicleState]:
        return [self.get_vehicle_state(vid) for vid in self._actors]

    def get_simulation_time(self) -> float:
        if self._world:
            return self._world.get_snapshot().timestamp.elapsed_seconds
        return self._sim_time

    def tick(self) -> None:
        if self._world:
            self._world.tick()
