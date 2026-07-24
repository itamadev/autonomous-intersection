from __future__ import annotations
import csv
from enum import Enum, auto
from typing import Callable, Dict, List, Optional, Union
from .data_collector import DataCollector
from .metrics_aggregator import MetricsAggregator, ScenarioMetrics
from .vehicle_spawner import VehicleSpawner
from ..carla_interface.i_carla_interface import ICarlaInterface
from ..carla_interface.world_state_provider import WorldStateProvider
from ..network.intersection_network import IntersectionNetwork
from ..agents.vehicle.vehicle_agent import VehicleAgent
from ..agents.vehicle.trajectory_planner import TrajectoryPlanner
from ..agents.vehicle.speed_controller import SpeedController
from ..protocol import ReservationRequest, ReservationGrant, ReservationDeny
from ..state.tile_grid import TileGrid
from ..state.vehicle_state import VehicleState, ReservationStatus


class TrafficDensity(Enum):
    LIGHT      = auto()   # ~200 vehicles/hour
    MODERATE   = auto()   # ~500 vehicles/hour
    HEAVY      = auto()   # ~900 vehicles/hour
    SATURATED  = auto()   # ~1200+ vehicles/hour


DENSITY_SPAWN_RATES: Dict[TrafficDensity, float] = {
    TrafficDensity.LIGHT:     200 / 3600,
    TrafficDensity.MODERATE:  500 / 3600,
    TrafficDensity.HEAVY:     900 / 3600,
    TrafficDensity.SATURATED: 1200 / 3600,
}

# Type alias for the request handler seam (AIM network or Webster baseline)
RequestHandler = Callable[
    [ReservationRequest, float],
    Union[ReservationGrant, ReservationDeny],
]

THROUGHPUT_INTERVAL_TICKS = 200  # record throughput every 10s at 20 ticks/s
APPROACH_DISTANCE_M = 50.0       # request sent when within this distance
DEFAULT_SPEED_MS = 8.0           # m/s (~29 km/h)


class ScenarioRunner:
    """
    Orchestrates experiment runs across traffic density levels.

    For each (density, policy_name) combination:
      1. Reset DataCollector and spawn state
      2. Configure VehicleSpawner with the Poisson spawn rate for that density
      3. Run the full tick loop for scenario_duration_s seconds
      4. Aggregate and store ScenarioMetrics

    Tick loop order (per PLAN.md / ARCHITECTURE.md):
      1. world_state_provider.refresh()
      2. VehicleSpawner.check_spawn() — spawn new vehicles
      3. _tick_agents()              — send requests, delegate to agent FSM
      4. _despawn_completed_vehicles()
      5. network.tick(current_timestep)
      6. _maybe_record_throughput()
      7. carla.tick()

    DataCollector is notified entirely within _maybe_send_request() —
    a single call site that wraps network.handle_request() without any
    modification to IntersectionNetwork or IntersectionManager.

    Constructor requires explicit dependency injection for testability.
    Use make_scenario_runner(config) to build from a YAML config dict.
    """

    SCENARIO_DURATION_S: int = 300
    DENSITY_SPAWN_RATES = DENSITY_SPAWN_RATES

    def __init__(
        self,
        carla: ICarlaInterface,
        network: IntersectionNetwork,
        world_state_provider: WorldStateProvider,
        tile_grid: Optional[TileGrid] = None,
        tick_rate: int = 20,
        scenario_duration_s: int = 300,
        rng_seed: Optional[int] = 42,
    ) -> None:
        """
        Args:
            carla:               ICarlaInterface implementation (mock or adapter).
            network:             Pre-built IntersectionNetwork.
            world_state_provider: WorldStateProvider wrapping the same carla.
            tile_grid:           TileGrid for TrajectoryPlanner. Defaults to 10×10.
            tick_rate:           Ticks per second. Default 20 (matches CARLA config).
            scenario_duration_s: Seconds per scenario run. Default 300.
            rng_seed:            Seed for VehicleSpawner RNG for reproducibility.
        """
        self._carla = carla
        self._network = network
        self._wsp = world_state_provider
        self._tile_grid = tile_grid or TileGrid(10, 10)
        self._tick_rate = tick_rate
        self._scenario_duration_s = scenario_duration_s
        self._rng_seed = rng_seed

        self._collector = DataCollector()
        self._aggregator = MetricsAggregator()
        self._results: List[ScenarioMetrics] = []

        # Per-scenario mutable state — reset in _reset_scenario()
        self._agents: Dict[str, VehicleAgent] = {}
        self._intersection_cleared_counts: Dict[str, int] = {}
        self._spawner: Optional[VehicleSpawner] = None
        self._controller = SpeedController(carla)
        self._planner = TrajectoryPlanner(self._tile_grid, 1.0 / tick_rate)

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def run_scenario(
        self,
        density: TrafficDensity,
        policy_name: str,
        request_handler: Optional[RequestHandler] = None,
    ) -> ScenarioMetrics:
        """
        Run a single scenario and return its metrics.

        Args:
            density:         One of the four TrafficDensity levels.
            policy_name:     Label for ScenarioMetrics (e.g. "FIFO", "Webster").
            request_handler: Optional override for network.handle_request().
                             Pass WebsterBaseline.handle_request for baseline runs.
                             When None, uses self._network.handle_request.

        Returns:
            ScenarioMetrics for this run. Also appended to self._results.
        """
        self._reset_scenario(density)
        handler: RequestHandler = request_handler or self._network.handle_request

        total_ticks = self._scenario_duration_s * self._tick_rate
        for tick in range(total_ticks):
            sim_time = self._carla.get_simulation_time()

            self._wsp.refresh()
            self._try_spawn(sim_time)
            self._tick_agents(sim_time, handler)
            self._despawn_completed_vehicles()
            self._network.tick(tick)
            self._maybe_record_throughput(tick, sim_time)
            self._carla.tick()

        scenario_name = density.name.capitalize()
        metrics = self._aggregator.aggregate(self._collector, scenario_name, policy_name)
        self._results.append(metrics)
        return metrics

    def run_all(
        self,
        policy_name: str,
        request_handler: Optional[RequestHandler] = None,
    ) -> List[ScenarioMetrics]:
        """
        Run all four density levels sequentially and return the full results list.

        Args:
            policy_name:     Label applied to all four ScenarioMetrics.
            request_handler: Optional override (e.g. WebsterBaseline handler).
        """
        return [
            self.run_scenario(d, policy_name, request_handler)
            for d in TrafficDensity
        ]

    def export_csv(self, path: str) -> None:
        """
        Write all accumulated ScenarioMetrics to a CSV file.

        Uses stdlib csv.DictWriter — no pandas required.
        Creates the parent directory if it does not exist.
        Overwrites any existing file at path.

        Args:
            path: Filesystem path for the output CSV (e.g. "results/aim.csv").
        """
        if not self._results:
            return

        import os
        os.makedirs(os.path.dirname(path) or ".", exist_ok=True)

        fieldnames = [
            "scenario_name", "policy_name",
            "total_grants", "total_denials", "denial_rate",
            "mean_wait_time_s", "p95_wait_time_s",
            "mean_throughput_vpm", "total_cancellations",
        ]
        with open(path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            for m in self._results:
                writer.writerow({
                    "scenario_name": m.scenario_name,
                    "policy_name": m.policy_name,
                    "total_grants": m.total_grants,
                    "total_denials": m.total_denials,
                    "denial_rate": round(m.denial_rate, 4),
                    "mean_wait_time_s": round(m.mean_wait_time, 4),
                    "p95_wait_time_s": round(m.p95_wait_time, 4),
                    "mean_throughput_vpm": round(m.mean_throughput_vpm, 4),
                    "total_cancellations": m.total_cancellations,
                })

    def print_summary(self) -> None:
        """Print all accumulated results to stdout."""
        for m in self._results:
            print(m)
            print()

    @property
    def results(self) -> List[ScenarioMetrics]:
        """Read-only view of accumulated ScenarioMetrics."""
        return list(self._results)

    # ------------------------------------------------------------------
    # Internal: scenario reset
    # ------------------------------------------------------------------

    def _reset_scenario(self, density: TrafficDensity) -> None:
        """
        Reset all per-scenario mutable state before a new run.

        Destroys all active vehicles, clears the agent registry, resets
        DataCollector, and reconfigures VehicleSpawner for the new density.
        """
        for vehicle_id in list(self._agents.keys()):
            self._network.deregister_vehicle(vehicle_id)
            self._carla.destroy_vehicle(vehicle_id)
        self._agents.clear()

        self._collector.reset()
        self._intersection_cleared_counts = {
            iid: 0 for iid in self._network.intersection_ids()
        }

        rate = DENSITY_SPAWN_RATES[density]
        if self._spawner is None:
            self._spawner = VehicleSpawner(
                spawn_rate=rate,
                carla=self._carla,
                seed=self._rng_seed,
            )
        else:
            self._spawner.reset(rate, seed=self._rng_seed)

    # ------------------------------------------------------------------
    # Internal: spawn
    # ------------------------------------------------------------------

    def _try_spawn(self, sim_time: float) -> None:
        """
        Check the Poisson timer and spawn a vehicle if the interval elapsed.

        Spawns at most one vehicle per tick to keep tick latency bounded.
        After spawning: registers the route, creates a VehicleAgent, and
        sets initial speed. The vehicle appears in the WorldStateProvider
        cache on the next tick (after the next refresh()).
        """
        assert self._spawner is not None
        result = self._spawner.check_spawn(sim_time)
        if result is None:
            return

        vehicle_id, config = result
        self._network.register_vehicle_route(
            vehicle_id,
            config.spawn_x, config.spawn_y,
            config.dest_x, config.dest_y,
        )
        agent = VehicleAgent(
            vehicle_id=vehicle_id,
            carla=self._carla,
            planner=self._planner,
            controller=self._controller,
            network=self._network,
        )
        self._agents[vehicle_id] = agent
        self._controller.set_target_speed(vehicle_id, DEFAULT_SPEED_MS)

    # ------------------------------------------------------------------
    # Internal: agent tick
    # ------------------------------------------------------------------

    def _tick_agents(self, sim_time: float, handler: RequestHandler) -> None:
        """
        Tick every active agent for one simulation step.

        For each agent:
          1. _maybe_send_request() — drives IDLE/DENIED → request → GRANTED/DENIED
          2. agent.tick()          — handles GRANTED (speed following) and
                                     CLEARING (_check_cleared fires network.on_vehicle_cleared)
          3. Mock transition:      GRANTED → CLEARING after one tick so that
                                     agent._check_cleared() fires on the next tick
          4. Post-clearance:       if route advanced, reset to IDLE and count clearance
        """
        for vehicle_id, agent in list(self._agents.items()):
            try:
                state = self._wsp.get(vehicle_id)
            except KeyError:
                continue  # vehicle spawned this tick, not yet in cache

            # Capture pre-tick route position for clearance detection
            route = self._network.get_route(vehicle_id)
            index_before = route.current_index if route else -1
            iid_before = route.current_intersection_id if route else None

            # Drive reservation protocol for IDLE / DENIED states
            self._maybe_send_request(vehicle_id, agent, state, sim_time, handler)

            # Delegate GRANTED / CLEARING / REQUESTING to the agent FSM
            agent.tick(state, sim_time)

            # Mock-mode transition: advance GRANTED → CLEARING after one tick
            # so that agent._check_cleared() fires on the following tick.
            # In Phase 2, this transition is driven by CARLA waypoint entry.
            if state.reservation_status == ReservationStatus.GRANTED:
                state.reservation_status = ReservationStatus.CLEARING
                # Teleport mock vehicle to intersection centre so the next
                # distance check resolves correctly for multi-hop routes.
                if iid_before:
                    node = self._network._topology.nodes.get(iid_before)
                    if node:
                        state.x = node.world_x
                        state.y = node.world_y

            # Detect clearance: route advanced or completed after agent tick
            route_now = self._network.get_route(vehicle_id)
            if (
                route_now is not None
                and iid_before is not None
                and (route_now.completed or route_now.current_index > index_before)
            ):
                # Clearance happened — count it and reset status to IDLE
                self._intersection_cleared_counts[iid_before] = (
                    self._intersection_cleared_counts.get(iid_before, 0) + 1
                )
                state.reservation_status = ReservationStatus.IDLE

                # In mock mode, teleport vehicle to the next intersection
                # so proximity check fires for the next hop
                if not route_now.completed and route_now.current_intersection_id:
                    next_node = self._network._topology.nodes.get(
                        route_now.current_intersection_id
                    )
                    if next_node:
                        state.x = next_node.world_x
                        state.y = next_node.world_y

    def _maybe_send_request(
        self,
        vehicle_id: str,
        agent: VehicleAgent,
        state: VehicleState,
        sim_time: float,
        handler: RequestHandler,
    ) -> None:
        """
        Send a ReservationRequest if the vehicle is within APPROACH_DISTANCE_M
        of its current target intersection and is in IDLE or DENIED state.

        This is the single call site for:
          - DataCollector.notify_request()
          - DataCollector.notify_grant() / notify_deny()

        No modifications to IntersectionNetwork or IntersectionManager needed.
        """
        if state.reservation_status not in (
            ReservationStatus.IDLE, ReservationStatus.DENIED
        ):
            return

        manager = self._network.current_manager_for(vehicle_id)
        if manager is None:
            return

        node = self._network._topology.nodes.get(manager.intersection_id)
        if node is None:
            return

        dist = ((state.x - node.world_x) ** 2 + (state.y - node.world_y) ** 2) ** 0.5
        if dist > APPROACH_DISTANCE_M:
            return

        speed = state.speed if state.speed > 0 else DEFAULT_SPEED_MS
        arrival_tick = self._planner.arrival_timestep(sim_time, dist, speed)
        entry_tile = self._tile_grid.tile_id(0, 0)
        exit_tile = self._tile_grid.tile_id(
            self._tile_grid.rows - 1, self._tile_grid.cols - 1
        )
        trajectory = self._planner.plan(state, arrival_tick, entry_tile, exit_tile)

        request = ReservationRequest(
            vehicle_id=vehicle_id,
            length=4.5,
            width=2.0,
            arrival_time=sim_time + dist / speed,
            speed=speed,
            trajectory=trajectory,
        )

        self._collector.notify_request(request.request_id, sim_time)
        result = handler(request, sim_time)

        if isinstance(result, ReservationGrant):
            self._collector.notify_grant(result, sim_time)
            agent.on_grant(result)
            state.reservation_status = ReservationStatus.GRANTED
            state.current_request_id = request.request_id
        else:
            self._collector.notify_deny(result, sim_time)
            agent.on_deny(result)
            state.reservation_status = ReservationStatus.DENIED

    # ------------------------------------------------------------------
    # Internal: despawn
    # ------------------------------------------------------------------

    def _despawn_completed_vehicles(self) -> None:
        """
        Remove vehicles whose route is complete from all registries.

        Called after agent ticks so that network.on_vehicle_cleared() has
        already been called and route.completed is True.
        """
        to_remove = [
            vid for vid in list(self._agents)
            if self._network.get_route(vid) is not None
            and self._network.get_route(vid).completed  # type: ignore[union-attr]
        ]
        for vehicle_id in to_remove:
            self._network.deregister_vehicle(vehicle_id)
            self._carla.destroy_vehicle(vehicle_id)
            del self._agents[vehicle_id]

    # ------------------------------------------------------------------
    # Internal: throughput
    # ------------------------------------------------------------------

    def _maybe_record_throughput(self, tick: int, sim_time: float) -> None:
        """
        Record a throughput snapshot every THROUGHPUT_INTERVAL_TICKS ticks.

        Formula: vpm = cleared_in_window / elapsed_minutes
        Window = THROUGHPUT_INTERVAL_TICKS / tick_rate seconds.
        Resets per-intersection counters after each measurement.
        """
        if tick == 0 or tick % THROUGHPUT_INTERVAL_TICKS != 0:
            return

        interval_seconds = THROUGHPUT_INTERVAL_TICKS / self._tick_rate
        elapsed_minutes = interval_seconds / 60.0

        for iid in self._network.intersection_ids():
            cleared = self._intersection_cleared_counts.get(iid, 0)
            vpm = cleared / elapsed_minutes if elapsed_minutes > 0 else 0.0
            self._collector.notify_throughput(iid, sim_time, vpm)
            self._intersection_cleared_counts[iid] = 0


# ------------------------------------------------------------------
# Factory
# ------------------------------------------------------------------

def make_scenario_runner(
    config: dict,
    carla: Optional[ICarlaInterface] = None,
) -> ScenarioRunner:
    """
    Build a ScenarioRunner from a parsed simulation_config.yaml dict.

    Args:
        config: Parsed YAML dict (output of yaml.safe_load).
        carla:  Optional pre-built ICarlaInterface. If None, builds CarlaSimMock.

    Returns:
        Fully configured ScenarioRunner ready for run_scenario() calls.
    """
    from ..carla_interface.carla_sim_mock import CarlaSimMock
    from ..network.factory import IntersectionNetworkFactory
    from ..agents.intersection.policies.fifo_policy import FIFOPolicy

    if carla is None:
        carla = CarlaSimMock()
        carla.connect()

    carla_cfg = config.get("carla", {})
    tick_rate = int(carla_cfg.get("tick_rate", 20))

    grid_cfg = config.get("tile_grid", {})
    tile_grid = TileGrid(
        rows=int(grid_cfg.get("rows", 10)),
        cols=int(grid_cfg.get("cols", 10)),
    )

    carla_world = getattr(carla, "_world", None)
    network = IntersectionNetworkFactory.build(
        policy_factory=FIFOPolicy,
        carla_world=carla_world,
        network_config=config.get("network"),
    )

    wsp = WorldStateProvider(carla)

    scenario_cfg = config.get("scenario", {})
    duration = int(scenario_cfg.get("duration_seconds", 300))

    return ScenarioRunner(
        carla=carla,
        network=network,
        world_state_provider=wsp,
        tile_grid=tile_grid,
        tick_rate=tick_rate,
        scenario_duration_s=duration,
        rng_seed=42,
    )
