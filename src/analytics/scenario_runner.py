from __future__ import annotations
import csv
import os
from typing import Callable, Dict, List, Optional, Union
from src.analytics.data_collector import DataCollector
from src.analytics.metrics_aggregator import MetricsAggregator
from src.analytics.scenario_metrics import ScenarioMetrics
from src.analytics.scenario_summary import ScenarioSummary
from src.analytics.mock_driver import MockDriver
from src.analytics.simulation_driver import ISimulationDriver
from src.analytics.spawn_config import SpawnConfig
from src.analytics.vehicle_spawner import VehicleSpawner
from src.sim_interface.i_sim_interface import ISimInterface
from src.sim_interface.world_state_provider import WorldStateProvider
from src.agents.intersection.intersection_manager import IntersectionManager
from src.network.intersection_network import IntersectionNetwork
from src.agents.vehicle.vehicle_agent import VehicleAgent
from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
from src.agents.vehicle.speed_controller import SpeedController
from src.protocol.reservation_deny import ReservationDeny
from src.protocol.reservation_grant import ReservationGrant
from src.protocol.reservation_request import ReservationRequest
from src.protocol.vehicle_priority import VehiclePriority
from src.state.tile_grid import TileGrid
from src.state.vehicle_dimensions import (
    DEFAULT_VEHICLE_LENGTH_M,
    DEFAULT_VEHICLE_WIDTH_M,
)
from src.state.traffic_volume_config import TrafficVolumeConfig
from src.state.reservation_status import ReservationStatus
from src.state.vehicle_state import VehicleState
from src.analytics.traffic_density import DENSITY_SPAWN_RATES, TrafficDensity
from src.config.simulation_config import SimulationConfig


# Type alias for the request handler seam (AIM network or Webster baseline)
RequestHandler = Callable[
    [ReservationRequest, float],
    Union[ReservationGrant, ReservationDeny],
]

THROUGHPUT_INTERVAL_TICKS = 200  # record throughput every 10s at 20 ticks/s
DEFAULT_APPROACH_DISTANCE_M = 50.0   # request sent when within this distance
DEFAULT_SPEED_MS = 8.0               # m/s (~29 km/h)
DEFAULT_LATE_ARRIVAL_THRESHOLD_S = 0.5

# Slack, in metres, on the approach test. The mock places every vehicle at
# exactly the approach distance — a fresh one from its spawn coordinates, a
# cleared one from MockDriver's offset — so a strict comparison passes only by
# an exact-zero margin. A geometry that makes the offset inexact by one part in
# 10^16 would then refuse every vehicle in the run, and a run where nobody asks
# reports zeros throughout. A micron is far below any distance that means
# anything here.
_APPROACH_TOLERANCE_M = 1e-6


class ScenarioRunner:
    """
    Orchestrates experiment runs across traffic density levels.

    For each (density, policy_name) combination:
      1. Reset DataCollector and spawn state
      2. Configure VehicleSpawner with the Poisson spawn rate for that density
      3. Run the full tick loop for scenario_duration_s seconds
      4. Aggregate and store ScenarioMetrics

    Tick loop order (see ARCHITECTURE.md §4):
      1. world_state_provider.refresh()
      2. VehicleSpawner.check_spawn() — spawn new vehicles
      3. _tick_agents()              — send requests, delegate to agent FSM
      4. _despawn_completed_vehicles()
      5. network.tick(current_timestep)
      6. _maybe_record_throughput()
      7. sim.tick()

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
        sim: ISimInterface,
        network: IntersectionNetwork,
        world_state_provider: WorldStateProvider,
        tile_grid: Optional[TileGrid] = None,
        tick_rate: int = 20,
        scenario_duration_s: int = 300,
        rng_seed: Optional[int] = 42,
        driver: Optional[ISimulationDriver] = None,
        approach_distance_m: float = DEFAULT_APPROACH_DISTANCE_M,
        default_speed_ms: float = DEFAULT_SPEED_MS,
        late_arrival_threshold_s: float = DEFAULT_LATE_ARRIVAL_THRESHOLD_S,
        density_spawn_rates: Optional[Dict[TrafficDensity, float]] = None,
        emergency_share: float = 0.0,
        spawn_configs: Optional[List[SpawnConfig]] = None,
    ) -> None:
        """
        Args:
            sim:                 ISimInterface implementation (SimMock or SumoAdapter).
            network:             Pre-built IntersectionNetwork.
            world_state_provider: WorldStateProvider wrapping the same sim.
            tile_grid:           TileGrid for TrajectoryPlanner. Defaults to 10×10.
            tick_rate:           Ticks per second. Default 20 (0.05s per step).
            scenario_duration_s: Seconds per scenario run. Default 300.
            rng_seed:            Seed for VehicleSpawner RNG for reproducibility.
            driver:              World-model strategy. Defaults to MockDriver, so a
                                 runner built on SimMock needs no extra wiring; pass
                                 a SumoDriver for a live SUMO run.
            approach_distance_m: How close a vehicle must be before it requests.
            default_speed_ms:    Floor for the speed a crossing is planned at.
            late_arrival_threshold_s:
                                 Drift a granted vehicle tolerates before it
                                 cancels. Passed to both the agents and the
                                 planner so the reservation window and the
                                 cancellation rule cannot disagree.
            density_spawn_rates: Arrival rate per density level, vehicles per
                                 second. Defaults to the standard sweep.
            spawn_configs:       Origin/destination blueprints vehicles are drawn
                                 from. Held here as well as passed to the spawner
                                 because the demand reaching one junction is
                                 derived from them.
        """
        self._sim = sim
        self._network = network
        self._wsp = world_state_provider
        self._tile_grid = tile_grid or TileGrid(10, 10)
        self._tick_rate = tick_rate
        self._scenario_duration_s = scenario_duration_s
        self._rng_seed = rng_seed
        self._approach_distance_m = approach_distance_m
        self._default_speed_ms = default_speed_ms
        self._late_arrival_threshold_s = late_arrival_threshold_s
        self._density_spawn_rates = density_spawn_rates or dict(DENSITY_SPAWN_RATES)
        self._emergency_share = emergency_share
        self._spawn_configs = list(
            spawn_configs or VehicleSpawner.DEFAULT_SPAWN_CONFIGS
        )

        self._collector = DataCollector()
        self._aggregator = MetricsAggregator()
        self._results: List[ScenarioMetrics] = []
        self._summaries: List[ScenarioSummary] = []

        # Per-scenario mutable state — reset in _reset_scenario()
        self._agents: Dict[str, VehicleAgent] = {}
        self._vehicle_priority: Dict[str, VehiclePriority] = {}
        self._intersection_cleared_counts: Dict[str, int] = {}
        self._unplannable_requests: int = 0
        self._requests_sent: int = 0
        self._failed_spawns: int = 0
        self._last_spawn_failure: str = ""
        self._spawner: Optional[VehicleSpawner] = None
        # The same speed the crossings are planned for, so the stop-line
        # ceiling can never command more than the vehicle is planned to do.
        self._controller = SpeedController(sim, cruise_speed_ms=default_speed_ms)
        self._driver = driver or MockDriver(
            network=network,
            tile_grid=self._tile_grid,
            planner=TrajectoryPlanner(
                self._tile_grid, 1.0 / tick_rate,
                arrival_tolerance_s=late_arrival_threshold_s,
            ),
            approach_distance_m=approach_distance_m,
        )
        # Taken from the driver, never built alongside it. The agents plan
        # trajectories with this planner and the runner derives the timestep it
        # expires reservations at from the same one, so the two cannot end up on
        # different time bases however the runner was constructed.
        self._planner = self._driver.planner

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def run_scenario(
        self,
        density: TrafficDensity,
        policy_name: str,
        request_handler: Optional[RequestHandler] = None,
        simulator_right_of_way: bool = False,
        seed: Optional[int] = None,
    ) -> ScenarioMetrics:
        """
        Run one of the four fixed density levels and return its metrics.

        The levels are deliberately fixed rather than drawn from observed traffic:
        this is the controller comparison, so demand has to be the controlled
        variable — equal for both controllers at each point, and spaced widely
        enough to reach saturation, where they differ most. Use
        run_calibrated_scenario() to replay a real hour's demand instead.

        Args:
            density:         One of the four TrafficDensity levels.
            policy_name:     Label for ScenarioMetrics (e.g. "FIFO", "Webster").
            request_handler: Optional override for network.handle_request().
                             Pass WebsterBaseline.handle_request for baseline runs.
                             When None, uses self._network.handle_request.
            simulator_right_of_way:
                             Whether the simulator arbitrates junction entry.
                             False for AIM, which replaces right-of-way with the
                             reservation protocol; True for the fixed-signal
                             baseline, where lights sit on top of ordinary
                             right-of-way rules rather than replacing them.
            seed:            Overrides the runner's RNG seed for this run, so the
                             same scenario can be repeated as independent samples.

        Returns:
            ScenarioMetrics for this run. Also appended to self._results.
        """
        return self._run(
            spawn_rate=self._density_spawn_rates[density],
            scenario_name=density.name.capitalize(),
            policy_name=policy_name,
            request_handler=request_handler,
            simulator_right_of_way=simulator_right_of_way,
            seed=seed,
        )

    def run_calibrated_scenario(
        self,
        hour: int,
        policy_name: str,
        traffic_volume: TrafficVolumeConfig,
        request_handler: Optional[RequestHandler] = None,
        simulator_right_of_way: bool = False,
        seed: Optional[int] = None,
    ) -> ScenarioMetrics:
        """
        Run a scenario at the demand actually observed during a given hour.

        This answers a different question from the density sweep. The sweep asks
        how the controllers scale as demand varies; this asks what the junction
        would have looked like on a real day at that hour, which is what connects
        the study to observed traffic rather than to chosen parameters.

        Args:
            hour:           Hour of day, 0-23, looked up in the volume dataset.
            policy_name:    Label for ScenarioMetrics.
            traffic_volume: Observed hourly counts.
            request_handler, simulator_right_of_way, seed: as run_scenario().

        Raises:
            KeyError: if the dataset has no entry for that hour — an unknown hour
                      is a missing measurement, not an hour with no traffic.
        """
        return self._run(
            spawn_rate=traffic_volume.spawn_rate_at(hour),
            scenario_name=f"{hour:02d}:00",
            policy_name=policy_name,
            request_handler=request_handler,
            simulator_right_of_way=simulator_right_of_way,
            seed=seed,
        )

    def _run(
        self,
        spawn_rate: float,
        scenario_name: str,
        policy_name: str,
        request_handler: Optional[RequestHandler] = None,
        simulator_right_of_way: bool = False,
        seed: Optional[int] = None,
    ) -> ScenarioMetrics:
        """Execute one scenario at a given spawn rate. Shared by both entry points."""
        self._sim.set_simulator_right_of_way(simulator_right_of_way)
        self._reset_scenario(spawn_rate, seed)
        handler: RequestHandler = request_handler or self._network.handle_request

        total_ticks = self._scenario_duration_s * self._tick_rate
        for tick in range(total_ticks):
            sim_time = self._sim.get_simulation_time()

            self._wsp.refresh()
            self._try_spawn(sim_time)
            self._tick_agents(sim_time, handler)
            self._despawn_completed_vehicles()
            # Expiry is keyed off the simulation clock, not the loop counter.
            # Trajectory timesteps are derived from absolute sim_time, and the
            # two only coincide while the clock starts at zero — in the second
            # and later scenarios of a run the loop counter restarts and would
            # stop expiring anything.
            self._network.tick(self._planner.timestep_at(sim_time))
            self._maybe_record_throughput(tick, sim_time)
            self._sim.tick()
            # Read collisions straight after the step that could have caused one.
            self._collector.notify_collisions(self._sim.collision_count())

        self._record_final_throughput_window(
            total_ticks, self._sim.get_simulation_time()
        )

        if self._unplannable_requests:
            # Loud, because the symptom is an absence: vehicles that never asked
            # do not appear as denials, and the run looks quieter than it was.
            print(f"[runner] {self._unplannable_requests} requests could not be "
                  f"planned in {scenario_name}/{policy_name} — those vehicles "
                  f"held at the stop line without ever asking. Check that the "
                  f"tile grid covers the junction box.")

        if self._failed_spawns:
            print(f"[runner] {self._failed_spawns} vehicles could not be spawned "
                  f"in {scenario_name}/{policy_name}, so the demand this run saw "
                  f"was lower than the one it is filed under. Last failure: "
                  f"{self._last_spawn_failure}")

        if not self._requests_sent:
            # A run where nobody asked reports zeros throughout — no grants, no
            # denials, a zero mean wait — and a zero mean wait is indistinguishable
            # on a plot from a controller that never made anyone wait. The mock
            # places vehicles at a fixed approach distance and has no motion of
            # its own, so an approach_distance_m below that produces exactly this
            # and used to produce it in complete silence.
            print(f"[runner] no reservation request was sent in "
                  f"{scenario_name}/{policy_name}. Every metric for this run is "
                  f"zero because nothing was ever asked, not because nothing had "
                  f"to wait. Check approach_distance_m ({self._approach_distance_m} m) "
                  f"against where vehicles are placed.")

        metrics = self._aggregator.aggregate(self._collector, scenario_name, policy_name)
        self._results.append(metrics)
        return metrics

    def run_repeated(
        self,
        density: TrafficDensity,
        policy_name: str,
        repeats: int = 3,
        request_handler: Optional[RequestHandler] = None,
        simulator_right_of_way: bool = False,
    ) -> ScenarioSummary:
        """
        Run one scenario several times with different seeds and summarise it.

        Each repetition uses seed = rng_seed + i, so runs are independent samples
        of the same scenario yet the whole set is reproducible. Arrivals are drawn
        from a Poisson process, so one run is a sample rather than the answer — the
        spread across repetitions is what shows whether a gap between controllers
        is real or noise.
        """
        if repeats < 1:
            raise ValueError("repeats must be at least 1.")

        base_seed = self._rng_seed if self._rng_seed is not None else 0
        runs = [
            self.run_scenario(
                density,
                policy_name,
                request_handler=request_handler,
                simulator_right_of_way=simulator_right_of_way,
                seed=base_seed + i,
            )
            for i in range(repeats)
        ]
        summary = self._aggregator.summarise(
            runs, density.name.capitalize(), policy_name
        )
        self._summaries.append(summary)
        return summary

    @property
    def summaries(self) -> List[ScenarioSummary]:
        """Read-only view of accumulated ScenarioSummary objects."""
        return list(self._summaries)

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

    def export_csv(self, path: str, policy_name: Optional[str] = None) -> None:
        """
        Write accumulated ScenarioMetrics to a CSV file.

        Uses stdlib csv.DictWriter — no pandas required.
        Creates the parent directory if it does not exist.
        Always overwrites any existing file at path, even when the selection is
        empty: leaving the previous run's file in place would let a run that
        produced nothing be read, and charted, as though it had produced the
        results sitting there from before.

        Args:
            path:        Filesystem path for the output CSV (e.g. "results/aim.csv").
            policy_name: Write only the rows for this policy. Results accumulate
                         across every run on this runner, so a baseline export
                         would otherwise also contain the AIM rows written before it.
        """
        rows = [
            m for m in self._results
            if policy_name is None or m.policy_name == policy_name
        ]
        os.makedirs(os.path.dirname(path) or ".", exist_ok=True)

        fieldnames = [
            "scenario_name", "policy_name",
            "total_grants", "total_denials", "denial_rate",
            "mean_wait_time_s", "p95_wait_time_s",
            "mean_throughput_vpm", "total_cancellations", "total_collisions",
        ]
        with open(path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            for m in rows:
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
                    "total_collisions": m.total_collisions,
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

    def spawn_rate_for(self, density: TrafficDensity) -> float:
        """
        Rate vehicles enter the *network* at for a density level, per second.

        Exposed so a baseline controller is calibrated to the demand actually
        being run. Reading the module default instead would time the signal for
        one demand while the simulation ran at another.

        This is the whole network's rate. A controller that models one junction
        wants junction_arrival_rate_for() instead.
        """
        return self._density_spawn_rates[density]

    def demand_by_scenario(self) -> Dict[str, float]:
        """
        Vehicles per hour behind each density label, as this runner ran them.

        Exposed for the figures, whose axis labels used to carry the shipped
        200/500/900/1200 whatever the configuration said. A run reconfigured to
        1500 veh/hr was plotted as "Heavy / 900 veh/hr", and the figures are
        what the report cites.
        """
        return {
            density.name.capitalize(): rate * 3600.0
            for density, rate in self._density_spawn_rates.items()
        }

    @property
    def junction_demand_ratio(self) -> float:
        """
        Share of the network-wide spawn rate that arrives at any one junction.

        Each spawned vehicle visits as many junctions as its route is long, and
        those visits are spread over every junction in the network, so the ratio
        is mean route length divided by junction count. On the shipped ring
        every route is two junctions long across four junctions, giving 0.5.

        Computed from the spawn blueprints and the topology, so it holds for any
        network the runner is given rather than being a constant for this one.
        """
        junctions = len(self._network.intersection_ids())
        if not junctions or not self._spawn_configs:
            return 1.0
        visits = [
            len(self._network.route_between(
                config.spawn_x, config.spawn_y, config.dest_x, config.dest_y
            ))
            for config in self._spawn_configs
        ]
        travelled = [count for count in visits if count]
        if not travelled:
            return 1.0
        return (sum(travelled) / len(travelled)) / junctions

    def junction_arrival_rate(self, spawn_rate: float) -> float:
        """Vehicles per second reaching one junction, from a network-wide rate."""
        return spawn_rate * self.junction_demand_ratio

    def junction_arrival_rate_for(self, density: TrafficDensity) -> float:
        """
        Demand one junction sees at a density level, vehicles per second.

        What a signal has to be timed for. Webster's formula describes a single
        junction, so feeding it the network-wide rate sizes the cycle for every
        vehicle in the simulation rather than for the ones that reach the
        junction being modelled — on the shipped ring, for twice the traffic.
        """
        return self.junction_arrival_rate(self._density_spawn_rates[density])

    @property
    def network(self) -> IntersectionNetwork:
        """The intersection network this runner drives."""
        return self._network

    @property
    def tick_rate(self) -> int:
        """Simulation steps per second."""
        return self._tick_rate

    @property
    def scenario_duration_s(self) -> int:
        """Simulated seconds per scenario run."""
        return self._scenario_duration_s

    def disconnect(self) -> None:
        """Shut down the underlying simulator connection."""
        self._sim.disconnect()

    # ------------------------------------------------------------------
    # Internal: scenario reset
    # ------------------------------------------------------------------

    def _reset_scenario(
        self, spawn_rate: float, seed: Optional[int] = None
    ) -> None:
        """
        Reset all per-scenario mutable state before a new run.

        Destroys all active vehicles, clears the agent registry, resets
        DataCollector, and reconfigures VehicleSpawner for the new spawn rate.

        Args:
            spawn_rate: Vehicles per second for the upcoming run.
            seed:       Overrides the runner's default seed. Passing a different
                        seed per repetition is what makes repeated runs of the
                        same scenario independent samples rather than copies.
        """
        for vehicle_id in list(self._agents.keys()):
            self._network.deregister_vehicle(vehicle_id)
            self._sim.destroy_vehicle(vehicle_id)
        self._agents.clear()

        self._collector.reset()
        self._unplannable_requests = 0
        self._requests_sent = 0
        self._failed_spawns = 0
        self._last_spawn_failure = ""
        self._vehicle_priority.clear()
        # The driver keeps per-vehicle records of its own — crossings in
        # progress — and nothing else empties them, so without this they
        # accumulate every vehicle of every scenario for the life of the process.
        self._driver.reset()
        # Managers carry grant/deny counters and a table of live reservations.
        # Left alone they accumulate across every scenario in the process, so
        # denial_rate and the network repr report lifetime totals rather than
        # this run's.
        self._network.reset()
        self._intersection_cleared_counts = {
            iid: 0 for iid in self._network.intersection_ids()
        }

        # Spawn times are absolute and the simulator's clock keeps running
        # between scenarios, so the spawner needs this run's epoch.
        start_time = self._sim.get_simulation_time()
        run_seed = self._rng_seed if seed is None else seed
        if self._spawner is None:
            self._spawner = VehicleSpawner(
                spawn_rate=spawn_rate,
                sim=self._sim,
                spawn_configs=self._spawn_configs,
                seed=run_seed,
                start_time=start_time,
                emergency_share=self._emergency_share,
            )
        else:
            self._spawner.reset(spawn_rate, seed=run_seed, start_time=start_time)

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
        try:
            result = self._spawner.check_spawn(sim_time)
        except RuntimeError as exc:
            # One vehicle the simulator would not insert. Counted and reported
            # at the end of the run rather than allowed to escape: unhandled, it
            # unwound through _run into main(), which catches only ConfigError
            # around the run block, so a 24-run sweep died mid-way and every
            # completed scenario was discarded unwritten.
            self._failed_spawns += 1
            self._last_spawn_failure = str(exc)
            return
        if result is None:
            return

        vehicle_id, config = result
        self._vehicle_priority[vehicle_id] = config.priority
        self._network.register_vehicle_route(
            vehicle_id,
            config.spawn_x, config.spawn_y,
            config.dest_x, config.dest_y,
        )
        agent = VehicleAgent(
            vehicle_id=vehicle_id,
            sim=self._sim,
            planner=self._planner,
            controller=self._controller,
            network=self._network,
            late_arrival_threshold_s=self._late_arrival_threshold_s,
            driver=self._driver,
        )
        agent.set_cancel_observer(self._collector.notify_cancel)
        self._agents[vehicle_id] = agent
        # No initial speed command: a fresh vehicle already cruises under the
        # simulator's own car-following model, and it is not yet addressable in
        # SUMO anyway. The agent takes over speed only once it holds a grant.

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
          3. driver.after_agent_tick() — advances junction occupancy, which the
                                     live driver reads from the simulator and the
                                     mock driver synthesises
          4. Post-clearance:       if route advanced, count the clearance and let
                                     the driver settle the vehicle onto its next leg
        """
        states = {}
        for vehicle_id in list(self._agents):
            try:
                states[vehicle_id] = self._wsp.get(vehicle_id)
            except KeyError:
                continue  # vehicle spawned this tick, not yet in cache

        # Every vehicle that has entered a junction is marked committed before
        # any request is judged. The loop below asks one agent for a reservation
        # before a later agent has ticked, so a vehicle that entered the
        # junction this tick was not yet committed when an emergency request was
        # evaluated against its tiles — it could be granted away, and the
        # crossing vehicle, already inside, is exempt from yielding. Two
        # vehicles in one space, from iteration order alone.
        for vehicle_id, state in states.items():
            self._agents[vehicle_id].note_junction_entry(state)

        for vehicle_id, state in states.items():
            agent = self._agents[vehicle_id]

            # Capture pre-tick route position for clearance detection
            route = self._network.get_route(vehicle_id)
            index_before = route.current_index if route else -1
            iid_before = route.current_intersection_id if route else None

            # Drive reservation protocol for IDLE / DENIED states
            asked = self._maybe_send_request(
                vehicle_id, agent, state, sim_time, handler
            )

            # Tell displaced vehicles at once, not at the end of the tick. A
            # vehicle displaced while still approaching is then still
            # approaching when it hears: it drops to IDLE and stays out. Delayed
            # to the end of the loop, its own driver step ran first and put it
            # into the junction, where on_preempted correctly exempts it from
            # stopping — so it crossed on tiles that now belonged to someone
            # else. The displacement was sound; only its delivery was late.
            # Only a request can displace anyone, so only a tick that made one
            # has anything to deliver.
            if asked is not None:
                self._notify_preempted_vehicles(asked)

            # Delegate GRANTED / DENIED / CLEARING to the agent FSM
            agent.tick(state, sim_time)

            self._driver.after_agent_tick(vehicle_id, state, iid_before)

            # The driver may have just put this vehicle into the junction, and
            # agents after it in this loop have not requested yet. Recording
            # commitment only before the loop left it displaceable for the rest
            # of the tick: an emergency request judged later took its tiles, and
            # on_preempted exempts it because it is already inside. Idempotent,
            # so re-checking here costs nothing when nothing changed.
            agent.note_junction_entry(state)

            # Detect clearance: route advanced or completed after agent tick
            route_now = self._network.get_route(vehicle_id)
            if (
                route_now is not None
                and iid_before is not None
                and (route_now.completed or route_now.current_index > index_before)
            ):
                self._intersection_cleared_counts[iid_before] = (
                    self._intersection_cleared_counts.get(iid_before, 0) + 1
                )
                state.reservation_status = ReservationStatus.IDLE
                self._driver.after_clearance(vehicle_id, state, route_now)

    def _notify_preempted_vehicles(self, manager: IntersectionManager) -> None:
        """
        Tell every vehicle whose reservation this manager just took over.

        Called immediately after a request, because a request is the only thing
        that can displace anyone: a vehicle displaced part-way through the agent
        loop must not be left holding a grant for the rest of it.

        The manager is required. It was optional, with None meaning 'drain the
        whole network' — and the caller passes None for every agent that did not
        request, which is most of them, so the sweep ran 2480 times against 17
        real drains over a 30 s run.
        """
        for vehicle_id in manager.drain_preemptions():
            agent = self._agents.get(vehicle_id)
            if agent is None:
                continue
            try:
                agent.on_preempted(self._wsp.get(vehicle_id))
            except KeyError:
                continue        # already gone from the world this tick

    def _maybe_send_request(
        self,
        vehicle_id: str,
        agent: VehicleAgent,
        state: VehicleState,
        sim_time: float,
        handler: RequestHandler,
    ) -> Optional[IntersectionManager]:
        """
        Send a ReservationRequest if the vehicle is within the approach distance
        of its current target intersection and is in IDLE or DENIED state.

        This is the single call site for:
          - DataCollector.notify_request()
          - DataCollector.notify_grant() / notify_deny()

        No modifications to IntersectionNetwork or IntersectionManager needed.

        Returns the manager the request went to, or None if none was sent — the
        only manager that can have displaced anyone this tick.
        """
        # IDLE only. A denied vehicle stays DENIED until its own retry window
        # opens, at which point VehicleAgent._handle_denial() returns it to IDLE
        # and this fires again. Requesting on DENIED as well would re-ask every
        # tick and ignore earliest_retry_time entirely.
        if state.reservation_status is not ReservationStatus.IDLE:
            return None

        manager = self._network.current_manager_for(vehicle_id)
        if manager is None:
            return None

        dist = self._driver.distance_to_intersection(
            vehicle_id, state, manager.intersection_id
        )
        if dist is None or not self._within_approach(dist):
            return None

        # Plan for the speed the vehicle will be doing when it crosses, not the
        # speed it happens to be doing now. A vehicle queued at a stop line is
        # barely moving, and planning at its current crawl both misstates its
        # arrival and inflates how long its body covers each tile — the tile is
        # held for length/speed seconds, which diverges as speed approaches zero.
        speed = max(state.speed, self._default_speed_ms)
        trajectory = self._driver.build_trajectory(
            vehicle_id, state, manager.intersection_id, sim_time, dist, speed
        )
        if not trajectory:
            # No crossing path available yet — retry on a later tick rather than
            # sending a request the manager would have to reject as malformed.
            #
            # Counted, because silence here is indistinguishable from success: a
            # vehicle whose path can never be planned holds at the stop line for
            # the whole run while the scenario reports no denials and no reason
            # for the queue behind it.
            self._unplannable_requests += 1
            return None

        arrival_time = self._driver.arrival_time(state, sim_time, dist, speed)
        request = ReservationRequest(
            vehicle_id=vehicle_id,
            length=DEFAULT_VEHICLE_LENGTH_M,
            width=DEFAULT_VEHICLE_WIDTH_M,
            arrival_time=arrival_time,
            arrival_timestep=self._planner.timestep_at(arrival_time),
            speed=speed,
            trajectory=trajectory,
            approach_id=state.road_id,
            approach_bearing=state.heading,
            priority=self._vehicle_priority.get(
                vehicle_id, VehiclePriority.NORMAL
            ),
        )

        # The agent must know who it is negotiating with before the response
        # lands: cancellation needs the manager, and _handle_idle does not run
        # for a vehicle's first junction.
        agent.set_target_manager(manager)

        self._requests_sent += 1
        self._collector.notify_request(request.vehicle_id, sim_time)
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

        return manager

    # ------------------------------------------------------------------
    # Internal: despawn
    # ------------------------------------------------------------------

    def _within_approach(self, distance_m: float) -> bool:
        """Whether a vehicle is close enough to the junction ahead to request."""
        return distance_m <= self._approach_distance_m + _APPROACH_TOLERANCE_M

    def _despawn_completed_vehicles(self) -> None:
        """
        Remove finished vehicles from all registries.

        Two things finish a vehicle: completing its route (the network has seen
        it clear its last intersection), or the simulator removing it because it
        drove off the end of the network. The second case must be handled
        explicitly — no clearance event will ever arrive for those vehicles, so
        without this they would leak into the agent registry and hold tiles for
        the rest of the run.

        Called after agent ticks so network.on_vehicle_cleared() has already run
        and route.completed is up to date.
        """
        to_remove = {
            vid for vid in self._agents
            if (route := self._network.get_route(vid)) is not None and route.completed
        }
        to_remove.update(
            vid for vid in self._driver.vanished_vehicle_ids() if vid in self._agents
        )

        for vehicle_id in to_remove:
            self._network.deregister_vehicle(vehicle_id)
            self._sim.destroy_vehicle(vehicle_id)
            self._vehicle_priority.pop(vehicle_id, None)
            self._driver.forget(vehicle_id)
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
        self._record_throughput_window(sim_time, THROUGHPUT_INTERVAL_TICKS)

    def _record_throughput_window(self, sim_time: float, window_ticks: int) -> None:
        """
        Emit one throughput sample per intersection and reset the counters.

        window_ticks is passed rather than assumed so a final short window is
        scaled by the time it actually covered. Dividing a partial window by the
        full interval would understate throughput at the end of every run.
        """
        elapsed_minutes = (window_ticks / self._tick_rate) / 60.0
        if elapsed_minutes <= 0:
            return

        for iid in self._network.intersection_ids():
            cleared = self._intersection_cleared_counts.get(iid, 0)
            self._collector.notify_throughput(iid, sim_time, cleared / elapsed_minutes)
            self._intersection_cleared_counts[iid] = 0

    def _record_final_throughput_window(self, total_ticks: int, sim_time: float) -> None:
        """
        Record the run's trailing partial window.

        A run of 6000 ticks samples at 200, 400 ... 5800, so the clearances in
        the last 200 ticks were counted and then thrown away when the run ended.
        Any run whose length is not a whole number of windows loses its tail.
        """
        remainder = total_ticks % THROUGHPUT_INTERVAL_TICKS
        trailing_ticks = remainder if remainder else THROUGHPUT_INTERVAL_TICKS
        self._record_throughput_window(sim_time, trailing_ticks)


# ------------------------------------------------------------------
# Factory
# ------------------------------------------------------------------

def make_scenario_runner(
    config: Union[SimulationConfig, dict, None] = None,
    sim: Optional[ISimInterface] = None,
    use_sumo: bool = False,
) -> ScenarioRunner:
    """
    Build a ScenarioRunner from a validated configuration.

    Args:
        config:   A SimulationConfig, or a raw dict which is validated here.
                  None uses defaults throughout.
        sim:      Optional pre-built ISimInterface. If None, builds SimMock
                  (or a connected SumoAdapter when use_sumo is set).
        use_sumo: Read the topology from the SUMO network file and drive the run
                  with SumoDriver, rather than the mock ring and MockDriver.

    Raises:
        ConfigError: if the configuration is malformed. Validation happens here
                     rather than at first use, so a bad setting is reported once
                     with the key that caused it instead of surfacing later as an
                     arithmetic error inside the tick loop.

    Returns:
        Fully configured ScenarioRunner ready for run_scenario() calls.
    """
    from src.sim_interface.sim_mock import SimMock

    if not isinstance(config, SimulationConfig):
        config = SimulationConfig(config or {})

    owns_sim = sim is None
    if sim is None:
        if use_sumo:
            from src.sim_interface.sumo_adapter import SumoAdapter
            sim = SumoAdapter(net_file=config.sumo_net_file)
            sim.connect(
                config_path=config.sumo_config_file,
                gui=config.sumo_gui,
                step_length=config.tick_duration,
            )
        else:
            sim = SimMock()
            sim.connect()

    try:
        return _assemble_runner(config, sim, use_sumo)
    except Exception:
        # A simulator started here must not outlive a failed build. Anything
        # after connect() can raise — an unreadable network file, an invalid
        # topology — and without this the SUMO process is orphaned with no
        # handle left to close it.
        if owns_sim:
            sim.disconnect()
        raise


def _policy_factory(config: SimulationConfig):
    """
    Build the factory for the configured scheduling policy.

    A factory rather than an instance because each intersection needs its own
    policy object: a policy that remembers anything about the vehicles it has
    granted must not share that memory across junctions.
    """
    from src.agents.intersection.policies.fifo_policy import FIFOPolicy
    from src.agents.intersection.policies.priority_policy import PriorityPolicy

    policies = {"fifo": FIFOPolicy, "priority": PriorityPolicy}
    policy_class = policies[config.scheduling_policy]
    return lambda: policy_class(retry_buffer_seconds=config.retry_buffer_seconds)


def _assemble_runner(
    config: SimulationConfig, sim: ISimInterface, use_sumo: bool
) -> ScenarioRunner:
    """Build the object graph around an already-connected simulator."""
    from src.analytics.mock_driver import MockDriver
    from src.analytics.sumo_driver import SumoDriver
    from src.network.factory import IntersectionNetworkFactory

    tile_grid = TileGrid(
        rows=config.tile_rows,
        cols=config.tile_cols,
        tile_size_m=config.tile_size_m,
    )

    network = IntersectionNetworkFactory.build(
        policy_factory=_policy_factory(config),
        net_file=config.sumo_net_file if use_sumo else None,
        network_config=config.network_section,
    )

    planner = TrajectoryPlanner(
        tile_grid, config.tick_duration,
        arrival_tolerance_s=config.late_arrival_threshold_s,
    )
    driver: ISimulationDriver = (
        SumoDriver(sim=sim, network=network, tile_grid=tile_grid, planner=planner)
        if use_sumo
        else MockDriver(
            network=network, tile_grid=tile_grid, planner=planner,
            approach_distance_m=config.approach_distance_m,
        )
    )

    rates = {
        density: config.density_spawn_rates[density.name.lower()]
        for density in TrafficDensity
    }

    return ScenarioRunner(
        sim=sim,
        network=network,
        world_state_provider=WorldStateProvider(sim),
        tile_grid=tile_grid,
        tick_rate=config.tick_rate,
        scenario_duration_s=config.scenario_duration_s,
        rng_seed=42,
        driver=driver,
        approach_distance_m=config.approach_distance_m,
        default_speed_ms=config.default_speed_ms,
        late_arrival_threshold_s=config.late_arrival_threshold_s,
        density_spawn_rates=rates,
        emergency_share=config.emergency_share,
    )
