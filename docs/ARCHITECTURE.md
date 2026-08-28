# Architecture Document — Autonomous Intersection Manager (SUMO + TraCI)
**Course 20973 — Workshop in Autonomous Systems Simulation**
**Author: Michal Brasal | Platform: SUMO + TraCI**

---

## Table of Contents

1. [System Overview](#1-system-overview)
2. [Architecture Layers](#2-architecture-layers)
3. [Component Reference](#3-component-reference)
4. [Reservation Protocol Flow](#4-reservation-protocol-flow)
5. [SUMO-Specific Design Decisions](#5-sumo-specific-design-decisions)
6. [Alternative Architectural Decisions](#6-alternative-architectural-decisions)
7. [SOLID Principles Mapping](#7-solid-principles-mapping)
8. [Edge Cases & Robustness](#8-edge-cases--robustness)
9. [KPI Definitions](#9-kpi-definitions)

---

## 1. System Overview

### Problem Statement

Conventional traffic signals operate on fixed or adaptive timing cycles, forcing vehicles to idle at red lights even when no conflicting traffic is present. In a world of connected autonomous vehicles, this is unnecessary: a vehicle knows exactly when it will arrive at an intersection, how fast it is travelling, and what path it will take. This information can be used to negotiate passage without physical signals at all.

### Solution

The Autonomous Intersection Manager (AIM) replaces traffic lights entirely with a **reservation-based protocol**. Each vehicle agent approaching an intersection broadcasts its trajectory — the exact set of intersection tiles it will occupy at each simulation timestep — to a dedicated `IntersectionManager` agent. The manager checks for conflicts in a shared `ReservationTable` and either **grants** passage (reserving those tiles) or **denies** it (returning the earliest available retry time).

The result is a fully decentralised execution (each vehicle acts independently) under centralised coordination (each intersection manager holds authority over its tile space).

### Platform: SUMO + TraCI

SUMO (Simulation of Urban MObility) is a purpose-built, open-source microscopic traffic simulator. TraCI (Traffic Control Interface) is its Python API for real-time control — analogous to CARLA's Python SDK but cross-platform and designed for traffic flow research.

**Why SUMO for this project:**
- Runs natively on macOS — no Ubuntu, no GPU, no blocked start
- Simulation runs far faster than real time — the full experiment grid (8 scenarios of 5 simulated minutes) completes in about a minute
- Purpose-built for traffic flow KPI measurement (exactly what this study measures)
- Installs entirely through pip: `eclipse-sumo` ships the binaries, `traci` the control API, `sumolib` the network reader
- Reports collisions itself, so the safety claim can be measured rather than asserted
- Large academic library of validated results — directly comparable to published work

### Scope

- **Platform**: SUMO 1.27 with the TraCI Python API
- **Network**: 4-intersection ring topology, built with `netconvert` from checked-in node and edge definitions
- **Demand**: Four fixed density levels for the headline comparison, with real hourly
  vehicle counts available in `traffic_volume.csv` for a separate calibrated run (§3.3)
- **Baseline comparison**: Fixed-signal timing (Webster's formula) via `WebsterBaseline`
- **Evaluation**: Four density levels — Light (200 veh/hr), Moderate (500), Heavy (900), Saturated (1200+)

---

## 2. Architecture Layers

Eight layers with strict unidirectional dependencies — each depends only on those
below it. Seven carry over unchanged from the CARLA design; the simulator interface
at the bottom was rewritten, and the world-model layer was added during the SUMO
work to hold the one thing that genuinely differs between a live run and a mock one
(§3.6a).

```
┌─────────────────────────────────────────────────────┐
│                  Analytics Layer                     │
│  DataCollector · MetricsAggregator · ScenarioRunner  │
├─────────────────────────────────────────────────────┤
│                  Network Layer                       │
│    IntersectionNetwork · Router · Topology           │
│    SumoNetworkLoader · IntersectionNetworkFactory    │
├──────────────────────┬──────────────────────────────┤
│    Agent Layer       │      Agent Layer              │
│    (Vehicle)         │      (Intersection)           │
│  VehicleAgent        │  IntersectionManager          │
│  TrajectoryPlanner   │  ConflictDetector             │
│  SpeedController     │  ISchedulingPolicy            │
├──────────────────────┴──────────────────────────────┤
│                  World-Model Layer                   │
│  ISimulationDriver · SumoDriver · MockDriver         │
├──────────────────────────────────────────────────────┤
│                  Protocol Layer                      │
│  ReservationRequest · Grant · Deny · Cancel          │
├──────────────────────────────────────────────────────┤
│                   State Layer                        │
│  TileGrid · ReservationTable · VehicleState          │
│  TrafficVolumeConfig                                 │
├──────────────────────────────────────────────────────┤
│                 Interface Layer                      │
│  ISimInterface · SumoAdapter · SimMock               │
│  WorldStateProvider                                  │
├──────────────────────────────────────────────────────┤
│               SUMO Simulation Layer                  │
│  SUMO Process (sumo/sumo-gui) · TraCI socket         │
│  network.net.xml · routes.rou.xml · simulation.sumocfg│
└──────────────────────────────────────────────────────┘
```

### Layer Responsibilities

| Layer | Responsibility | SUMO Dependency |
|---|---|---|
| SUMO Simulation | 2D microscopic traffic physics, vehicle kinematics | Yes — external process |
| Interface | Abstracts TraCI API; enables OS-agnostic testing | Adapter: Yes; Mock: No |
| State | Shared data structures — tile grid, reservation table | No |
| Protocol | Message definitions — the language agents speak | No |
| Agent (Vehicle) | Individual vehicle decision-making and speed control | Via Interface only |
| Agent (Intersection) | Scheduling, conflict detection, tile management | No |
| World Model | How a run reads geometry and advances vehicles through junctions | Via Interface only |
| Network | Multi-intersection graph, routing, topology loading | Loader: reads `.net.xml` |
| Analytics | Observation, metrics collection, KPI reporting | No |

### What Changed vs. CARLA Architecture

| Layer | CARLA | SUMO |
|---|---|---|
| Bottom layer | Unreal Engine 4 / CARLA server | SUMO process + TraCI socket |
| Interface concrete | `CarlaAdapter` | `SumoAdapter` |
| Interface abstract | `ICarlaInterface` | `ISimInterface` (renamed) |
| Topology loader | `CarlaTopologyLoader` (BFS over waypoints) | `SumoNetworkLoader` (parse `.net.xml`) |
| Trajectory | CARLA waypoint API | SUMO internal edge shapes |
| Agent FSM hooks | `actor.get_transform()` | `traci.vehicle.*` queries |
| Everything else | Unchanged | Unchanged |

---

## 3. Component Reference

### 3.1 SUMO Simulation Layer

#### SUMO Process
SUMO runs as a separate process, controlled entirely via the TraCI socket protocol. It manages vehicle kinematic physics (acceleration/deceleration models, lane changes, following behaviour) using the Krauss car-following model by default.

Operating mode: **synchronous** — `traci.simulationStep()` advances time by one configured step (`--step-length 0.05` for 20 steps/second, matching the original CARLA tick rate). The simulation does not advance until the Python controller calls `simulationStep()`.

#### Network Definition (`.net.xml`)
A 4-intersection ring with 4-way junctions, 2-lane roads, 100m between junction centres
and a 50 km/h limit. Built by `sumo/build_network.sh`, which runs `netconvert` over
checked-in node and edge definitions rather than a generated grid — that gives exact
control of junction ids and coordinates:

```xml
<!-- sumo/network.nod.xml -->
<node id="INT_01" x="0.0"   y="0.0"   type="priority"/>
<node id="INT_02" x="100.0" y="0.0"   type="priority"/>
<!-- plus 8 outer stub nodes, one per approach -->
```

The junctions sit at exactly the coordinates `MockTopologyLoader` and `VehicleSpawner`
already assumed, so a SUMO run and a mock run place vehicles in the same world. The
build script passes `--offset.disable-normalization`; without it `netconvert` shifts the
network so its minimum corner is the origin, moving `INT_01` to (50,50) and silently
desynchronising the two.

Junction type stays `"priority"`. Right-of-way is switched off per vehicle at runtime
instead (§5.4), because it is a property of the controller under test, not of the road.

#### Routes Definition (`.rou.xml`)
Defines the vehicle type and 8 named routes, one per approach direction. Route ids are
positional (`approach_0`…`approach_7`) and line up with `VehicleSpawner`'s spawn
configurations, so index N enters from the same direction in SUMO as in the mock:

```xml
<vType id="aim_vehicle" accel="2.6" decel="4.5" sigma="0.0"
       length="4.5" width="2.0" minGap="2.5" maxSpeed="13.9"/>
<route id="approach_0" edges="W1_INT_01 INT_01_INT_02 INT_02_E2"/>
<route id="approach_1" edges="E2_INT_02 INT_02_INT_01 INT_01_W1"/>
<!-- ... 6 more routes ... -->
```

---

### 3.2 Interface Layer

#### `ISimInterface` *(Abstract — renamed from `ICarlaInterface`)*

The single seam between agent code and any simulator. The contract is simulator-agnostic: it speaks in vehicle ids, world coordinates, speeds and junction ids, and exposes no SUMO type. Every unit test drives it through `SimMock`.

```python
class ISimInterface(ABC):
    # Connection
    def connect(self, **kwargs) -> None: ...
    def disconnect(self) -> None: ...

    # Vehicles
    def spawn_vehicle(self, blueprint_id: str, spawn_point_index: int) -> str: ...
    def destroy_vehicle(self, vehicle_id: str) -> None: ...
    def set_speed(self, vehicle_id: str, speed: float) -> None: ...
    def release_speed_control(self, vehicle_id: str) -> None: ...
    def set_simulator_right_of_way(self, enabled: bool) -> None: ...

    # State
    def get_vehicle_state(self, vehicle_id: str) -> VehicleState: ...
    def get_all_vehicle_states(self) -> List[VehicleState]: ...
    def get_simulation_time(self) -> float: ...
    def collision_count(self) -> int: ...

    # Road network
    def next_junction(self, vehicle_id: str) -> Optional[Tuple[str, float]]: ...
    def junction_path(self, vehicle_id: str) -> Sequence[Tuple[float, float]]: ...

    def tick(self) -> None: ...
```

Two contract decisions are worth calling out:

**`spawn_vehicle` keeps an index, not a route id.** The interface speaks of "approach
direction N", which `SumoAdapter` maps to the `approach_N` route in `routes.rou.xml`
and `SimMock` maps to the matching entry coordinate. A SUMO route id in the signature
would have leaked a simulator concept into every caller and broken the mock.

**The road-network queries exist so no agent imports `traci`.** `next_junction()` and
`junction_path()` answer "how far to the junction" and "which way through it" in plain
world coordinates. Without them `VehicleAgent` would have to call TraCI directly,
which is precisely the coupling the interface exists to prevent — and would have made
the FSM untestable without a running simulator.

#### `SumoAdapter`
Concrete `ISimInterface` implementation using TraCI. Starts the SUMO process, opens the TraCI socket, and translates interface calls into TraCI API calls.

Key TraCI calls:

| Interface method | TraCI call |
|---|---|
| `connect()` | `traci.start(["sumo", "-c", config_path])` |
| `disconnect()` | `traci.close()` |
| `spawn_vehicle()` | `traci.vehicle.add(id, route, depart=t)` |
| `destroy_vehicle()` | `traci.vehicle.remove(id)` |
| `set_speed()` | `traci.vehicle.setSpeed(id, speed)` |
| `get_vehicle_state()` | `traci.vehicle.getPosition()` + `getSpeed()` + `getRoadID()` + `getAngle()` |
| `get_simulation_time()` | `traci.simulation.getTime()` |
| `tick()` | `traci.simulationStep()` |

`VehicleState` gains a new `road_id: str` field — the SUMO edge ID the vehicle is currently on. This is used by `VehicleAgent._check_cleared()` to detect intersection exit (internal SUMO edges start with `:`).

#### `SimMock`
The in-memory stub for unit tests. Junction geometry is injectable, so `VehicleAgent`'s
full FSM — including junction entry and clearance — is testable with no simulator.
Spawn index N places the vehicle at the same approach entry point that `SumoAdapter`
maps to route `approach_N`, so an index means the same direction in both.

#### `WorldStateProvider`
Fetches and caches all vehicle states once per tick, guaranteeing every agent sees the
same world within a tick.

It also decides which fields survive a refresh, and that distinction is load-bearing:

- **Observed** — position, speed, heading, road. Owned by the simulator, overwritten every tick.
- **Protocol** — reservation status, request id, target intersection, late-arrival delta.
  Owned by AIM, meaningless to the simulator, and carried across the refresh.

Carrying the protocol fields is what makes the two adapters interchangeable. `SimMock`
returns the same mutable objects each tick and would preserve them by accident;
`SumoAdapter` rebuilds a snapshot from TraCI every tick and would otherwise reset every
vehicle to IDLE — so each would re-request a reservation it already held and be denied
by its own grant, and nothing would ever cross an intersection.

---

### 3.3 State Layer

Unchanged from CARLA design.

#### `VehicleState` — one new field

```python
@dataclass
class VehicleState:
    vehicle_id: str
    x: float
    y: float
    speed: float
    heading: float
    road_id: str = ""        # NEW: SUMO edge ID; starts with ":" if inside a junction
```

The `road_id` field enables `_check_cleared()` without any additional TraCI calls in the agent tick — it's already in the state snapshot.

#### `TrafficVolumeConfig`

Loads observed hourly vehicle counts from `config/traffic_volume.csv` and converts them
to spawn rates: `spawn_rate_at(hour)` returns vehicles per second, and `peak_hour()`
returns the busiest hour in the dataset (17:00, at 1050 veh/hr).

**What drives the headline comparison.** The four-density grid does *not* use this
dataset. It uses four fixed levels — Light 200, Moderate 500, Heavy 900, Saturated
1200 veh/hr — held identical across the AIM and baseline runs.

That is deliberate. The study's question is how the two controllers compare *as demand
varies*, which needs demand to be the controlled variable: equal for both controllers at
each point, and spaced widely enough to show where the curves diverge. Real hourly
counts are neither — they cluster around typical daytime volumes and would leave the
saturation region, where the two controllers differ most, unsampled.

**What the dataset is for.** A separate calibrated run: replay a real hour's demand and
report what AIM does with it. That answers a different and complementary question — not
"how do the controllers scale" but "what would this junction have looked like on a real
evening". It is the natural bridge from a parameter sweep to a claim about actual
traffic; see RESULTS.md §3.6 for the calibrated peak-hour run it feeds.

`VehicleSpawner` already accepts an arbitrary spawn rate, so the wiring is a matter of
sourcing that rate from `TrafficVolumeConfig` rather than from `DENSITY_SPAWN_RATES`;
no component needs to change shape.

---

### 3.4 Protocol Layer

Unchanged. All four message types (`ReservationRequest`, `ReservationGrant`, `ReservationDeny`, `ReservationCancel`) are pure Python dataclasses with no simulator dependency.

---

### 3.5 Agent Layer — Intersection

Unchanged. `IntersectionManager`, `ConflictDetector`, `FIFOPolicy`, `PriorityPolicy` and `ISchedulingPolicy` have no simulator dependency and required no modifications.

---

### 3.6 Agent Layer — Vehicle

`VehicleAgent`'s FSM skeleton is unchanged. The five stubs are implemented against
`ISimInterface` — the agent never imports `traci`, so the same FSM runs unmodified
against `SimMock` and against live SUMO.

#### `_handle_idle()` — track the intersection ahead
Asks the interface for the junction ahead and its distance along the road. The vehicle
stays IDLE until `ScenarioRunner` sees it within approach distance and issues the
request; the runner owns that step because it also owns the `DataCollector`
instrumentation wrapped around the protocol exchange.

While ungranted, the agent holds the vehicle to a speed it can still stop at the line
from (§5.5) — this is what makes the protocol enforcing rather than advisory.

```python
def _hold_at_stop_line(self, state: VehicleState) -> None:
    if state.is_in_junction:
        return
    distance_m = self._distance_to_junction_ahead(state)
    if distance_m is None:
        self._sim.release_speed_control(self.vehicle_id)
        return
    self._controller.brake_for_stop_line(self.vehicle_id, distance_m=distance_m)
```

The distance comes from the same `ISimulationDriver` the request path measures
against, not from the simulator directly. Asking two different sources let the
stop-line rule and the reservation disagree about whether a junction was even
ahead.

#### `_follow_grant()` — execute speed profile
Indexes into the granted `speed_profile` list by elapsed ticks since `confirmed_arrival_time`. Calls `adapter.set_speed()` each tick.

#### `_handle_denial()` — hold and retry
Holds the vehicle at the stop-line limit while waiting for `earliest_retry_time`, then transitions back to `IDLE`, triggering a fresh `ReservationRequest` on the next tick.

`earliest_retry_time` is `current_time + retry_buffer_seconds`. Anchoring it to
the vehicle's predicted *arrival* instead made the deadband travel time plus the
buffer, so on a configured buffer of one second a vehicle refused at the line
retried after 1 s and one refused 50 m back was held for 8.8 s — the same
setting meaning two different things depending on where the vehicle happened to
be.

#### `_check_late_arrival()` — cancel on trajectory drift
Compares current simulation time against the grant's deadline. A reservation
policy times a grant to the vehicle's own kinematics, so the deadline is
`confirmed_arrival_time + LATE_ARRIVAL_THRESHOLD_S` (default 0.5s); a controller
that instead grants a window of its own states it in `ReservationGrant.valid_until`,
and that is used where present. The fixed signal does exactly that: a queue
discharges together, so a vehicle held up behind others is still entitled to
cross until its green ends.

Past the deadline the agent sends a `ReservationCancel` and resets to `IDLE` —
but only once the release has actually happened. The transition used to be
unconditional while the cancel itself was a silent no-op for a grant carrying no
request id, which returned the vehicle to `IDLE` with its tiles still reserved
under its own name.

#### `_check_cleared()` — detect junction exit
SUMO internal junction edges have IDs starting with `:` (e.g., `:INT_NORTH_0_0`). When `state.road_id` no longer starts with `:`, the vehicle has fully exited the junction.

```python
def _check_cleared(self, state: VehicleState) -> None:
    if self._inside_junction and not state.road_id.startswith(":"):
        self._manager.on_vehicle_cleared(self._vehicle_id)
        self._state = AgentState.IDLE
        self._inside_junction = False
    elif state.road_id.startswith(":"):
        self._inside_junction = True
```

#### `TrajectoryPlanner`
Replaces geometric approximation with SUMO internal edge shape data:

1. Get the vehicle's planned route via `traci.vehicle.getRoute()`
2. Filter to internal junction edges (IDs starting with `:`)
3. Get each edge's lane shape via `traci.lane.getShape(edge + "_0")`
4. Map each coordinate point (inflated by 0.3m safety buffer) to a `tile_id` in `TileGrid`
5. Assign timesteps based on constant-speed traversal at grant speed

`TileGrid` gains a new method `tile_id_from_xy(x, y)` that converts world coordinates (metres, matching SUMO's coordinate system) to a tile ID given the intersection's origin coordinates and tile size.

---

### 3.6a World-Model Layer

#### `ISimulationDriver` *(Abstract)*
`ScenarioRunner` owns the experiment — spawn timing, tick order, metrics — and is
identical for every backend. What differs between a live run and a mock run is how
the world answers three questions, and this interface isolates exactly those:

1. How far is the vehicle from the intersection it is approaching?
2. What path will it take through that intersection?
3. How does a vehicle physically progress into and out of a junction?

#### `SumoDriver`
Answers all three from the road network: distance measured along the road, the real
turning curve through the junction, and the simulator's own transitions on and off
its internal roads. Also reports vehicles SUMO removed on arrival, which must be
deregistered because no clearance event will ever arrive for them.

#### `MockDriver`
Supplies the same answers synthetically for runs with no road network: straight-line
distance and a straight tile-to-tile crossing. Junction entry and exit are synthesised
by writing the same `:`-prefixed road markers SUMO produces, so `VehicleAgent` runs
its real clearance logic rather than a test-only shortcut — a mock run exercises the
same FSM transitions a live run does.

**Each approach crosses its own space.** The entry and exit tiles come from the
vehicle's bearing, each direction taking the lane right of the centre line as
traffic driving on the right would. Opposing through movements then run parallel
and never share a tile, while crossing movements meet in the middle and conflict —
the conflict structure of a real four-arm junction. Both tiles used to be
constants, one corner to the other, so all four approaches reserved the same
diagonal and any two vehicles arriving together conflicted whatever their
directions: `--mock` measured a single-server queue rather than a reservation
grid, and its denial rate was not comparable with a SUMO run's.

**A crossing lasts exactly as long as its reservation.** The time a vehicle
occupies the junction is taken from the trajectory it was granted, not from a
constant derived from the grid and a fixed speed. The two disagreed — 55 ticks
held against a 37-tick window at 13.7 m/s — so a vehicle stood on tiles the
manager had already freed and could already have granted to somebody else, which
the mock has no collision detection to catch.

Adding a third backend means adding an implementation here and changing nothing in
`ScenarioRunner` (Open/Closed).

---

### 3.7 Network Layer

#### `IntersectionNetwork`, `Router`, `Topology`
Unchanged. No simulator dependency.

#### `SumoNetworkLoader`
New class implementing the `ITopologyLoader` strategy for SUMO networks. Uses `sumolib` to parse `.net.xml`:

```python
import sumolib

class SumoNetworkLoader:
    def load(self, net_file: str) -> Topology:
        net = sumolib.net.readNet(net_file)
        topology = Topology()
        junctions = [n for n in net.getNodes()
                     if len(n.getIncoming()) >= 3]  # 3+ incoming = real junction
        for j in junctions:
            x, y = j.getCoord()
            topology.add_node(j.getID(), x=x, y=y)
        for j in junctions:
            for edge in j.getOutgoing():
                dest_id = edge.getToNode().getID()
                if topology.has_node(dest_id):
                    travel_time = edge.getLength() / 13.9  # 50 km/h in m/s
                    topology.add_edge(j.getID(), dest_id, weight=travel_time)
        return topology
```

`make_topology_loader(net_file=..., network_config=...)` picks the loader from
whether a SUMO network file was supplied: a live run passes one and gets
`SumoNetworkLoader`, a mock run passes none and gets `MockTopologyLoader`. The
presence of the file, rather than a platform name, is the signal — which keeps
mock runs available on a machine that has SUMO installed.

---

### 3.8 Analytics Layer

#### `DataCollector`, `MetricsAggregator`, `ScenarioRunner`, `ResultsExporter`
Unchanged. No simulator dependency.

#### `ScenarioRunner` — tick loop with SUMO

```python
# Tick execution order (per simulation step)
def _tick(self, sim_time: float) -> None:
    states = self._world_state.refresh()          # pull TraCI state into cache
    for agent in self._agents:
        agent.tick(states, sim_time)              # agents read cache, send protocol msgs
    for manager in self._managers:
        manager.tick(sim_time)                    # purge expired tile reservations
    self._record_throughput(sim_time)             # snapshot vehicles cleared this tick
    self._adapter.tick()                          # traci.simulationStep()
```

#### `WebsterBaseline`
Unchanged. The baseline controller runs through the same `ScenarioRunner` with the AIM managers replaced by `WebsterBaseline` instances. SUMO's TLS system is left in its default disabled state — `WebsterBaseline` issues `deny` responses directly in Python, controlling access timing without touching SUMO's signal API.

---

## 4. Reservation Protocol Flow

Identical to the CARLA design. The protocol is simulator-agnostic.

```
VehicleAgent                IntersectionManager           ReservationTable
     │                              │                            │
     │── detect junction via ──────>│                            │
     │   driver distance_to_       │                            │
     │   intersection()            │                            │
     │                              │                            │
     │── ReservationRequest ───────>│                            │
     │   (trajectory, speed,        │── find_conflict() ────────>│
     │    arrival_time)             │<── None / TileTimePair ────│
     │                              │                            │
     │                   [GRANT path]                            │
     │<── ReservationGrant ─────────│── reserve() ─────────────>│
     │   (speed_profile,            │                            │
     │    confirmed_arrival)        │                            │
     │                              │                            │
     │   traci.setSpeed() per tick  │                            │
     │   traverse junction          │                            │
     │   (road_id starts with ":")  │                            │
     │                              │                            │
     │── on_vehicle_cleared() ──────│── release(vehicle_id) ────>│
     │   (road_id no longer ":")    │   [tiles freed]            │
     │                              │                            │
     │                   [DENY path]                             │
     │<── ReservationDeny ──────────│                            │
     │   (earliest_retry_time)      │                            │
     │                              │                            │
     │   traci.setSpeed(decelerate) │                            │
     │   wait for retry_time        │                            │
     │── ReservationRequest ───────>│  [retry]                   │
```

### Tick Execution Order

```
1. world_state_provider.refresh()         — pull all TraCI states into cache
2. for each vehicle_agent:
       agent.tick(state, sim_time)         — agents read cache, send protocol messages
3. for each intersection_manager:
       manager.tick(current_timestep)      — purge expired tile reservations
4. data_collector.notify_throughput(...)  — record vehicles cleared this tick
5. adapter.tick()                         — traci.simulationStep() advances SUMO by 0.05s
```

---

## 5. SUMO-Specific Design Decisions

### 5.1 Junction Detection: `getNextTLS()` vs. Proximity Check

**Chosen:** the vehicle's remaining distance along its current road — `edge.getLength() − lane_position` — with the junction taken from that road's far end.

**Rationale:** Distance measured along the road respects network topology, so a vehicle on a road that merely passes near a junction is never a false positive. It also needs no extra TraCI call: lane position is already part of the per-tick state subscription.

**Alternative rejected:** `traci.vehicle.getNextTLS()`. This was the original plan, but it only reports junctions that carry a traffic light system. The generated network has no signals — AIM replaces them — so `getNextTLS()` returns nothing and no vehicle would ever detect an intersection.

**Alternative rejected:** Euclidean distance to junction coordinates. Fails on roads that run close to but not toward a junction.

---

### 5.2 Junction Exit Detection: `road_id.startswith(":")`

**Chosen:** SUMO internal junction edges have IDs starting with `:junction_id_N_M`. When a vehicle transitions from a `:` edge back to a named edge, it has exited the junction.

**Rationale:** Zero extra TraCI calls — `road_id` is already read once per tick as part of `get_vehicle_state()`. Detection is exact: the transition happens at the precise moment SUMO considers the vehicle to have left the junction area.

**Alternative rejected:** Euclidean distance from junction centre. SUMO junctions are not perfect circles — a distance threshold would either miss late-clearing vehicles or trigger early for wide junctions.

---

### 5.3 Speed Control: `traci.vehicle.setSpeed()` vs. SUMO Autopilot

**Chosen:** `traci.vehicle.setSpeed(id, speed)` overrides SUMO's car-following model with a fixed target speed for that tick. The agent calls this every tick while in `GRANTED` state.

**Rationale:** Gives the agent full control of speed independent of SUMO's internal following model. The grant's `speed_profile` is an exact sequence of target speeds — indexing by elapsed ticks and calling `setSpeed()` implements it directly.

**Alternative rejected:** `traci.vehicle.slowDown()` — applies a deceleration over a duration, which conflicts with the per-tick indexed speed profile.

**Note:** Outside of `GRANTED` state, agents call `setSpeed(-1)` to return control to SUMO's car-following model. This prevents vehicles from holding a stale speed target when not in a managed traversal.

---

### 5.4 Who Arbitrates Junction Entry

SUMO applies its own right-of-way rules at junctions. Left on, they would both mask AIM's effect and add delays that are not AIM's; turned off for everyone, the fixed-signal baseline becomes an unrealistically unsafe strawman.

**Chosen:** right-of-way enforcement is a per-run property, set through `ISimInterface.set_simulator_right_of_way()`, which `SumoAdapter` implements as the vehicle speed-mode bitmask.

| Run | Speed mode | Who decides who enters |
|---|---|---|
| AIM | 23 (bit 3 cleared) | The reservation protocol |
| Fixed-signal baseline | 31 (all checks) | The signal, over SUMO's ordinary rules |

Clearing only bit 3 leaves safe car-following and the acceleration and deceleration limits intact, so vehicles remain physically realistic — only junction arbitration changes hands.

**Alternative rejected:** encoding it in the network as junction type `"right_before_left"`. That is a property of the road, not of the controller under test, so both runs would have had to share it and the baseline would have been measured without the safety rules a real signalised junction has.

**Verification.** With right-of-way disabled and no reservation protocol, a 5-minute saturated run produces junction collisions. The same run under AIM produces none — see §8.

---

### 5.5 Enforcing the Protocol at the Stop Line

A reservation protocol that only advises is not a safety mechanism. Early runs collided inside junctions because a vehicle denied close to the intersection could not shed enough speed and crossed space it had never reserved.

**Chosen:** a vehicle without a grant is held to the fastest speed from which it can still stop at the line — `v = sqrt(2·a·s)`, from `v² = 2as`. Far away this is above any road speed and imposes nothing; close in it brings the vehicle smoothly to rest at the line.

**Rationale:** it makes junction entry without a grant impossible rather than merely unlikely, and it degrades gracefully — the constraint tightens continuously with distance instead of switching on at a threshold.

**Alternative rejected:** a fixed deceleration ramp. It cannot stop a vehicle that was refused close to the junction, which is exactly the case that causes collisions.

**Note:** the limit is commanded directly, never clamped to the vehicle's current speed. Clamping ratchets — a vehicle at rest re-imposes zero on itself every tick and can never pull away, deadlocking every queue at a red light.

---

### 5.6 Reserving a Window Rather Than an Instant

A trajectory is planned from a predicted arrival and a constant traversal speed, but real vehicles drift off that prediction: traffic slows them, and SUMO's car-following model overrides the granted profile whenever holding it would be unsafe.

**Chosen:** each tile is held for ±0.5s around its predicted occupancy, matching `VehicleAgent`'s late-arrival threshold. A vehicle that drifts further than that cancels and re-requests rather than relying on the padding.

Both planners do this. `plan_from_path()` derives the window from the traced
path; `plan()`, the straight-line approximation used for mock runs, derives it
from the time to cross a tile plus the time for the body to clear it. The two
may approximate the geometry differently, but not the occupancy: a tile booked
for a single instant leaves the table exclusive in name only, and conflict
detection then never fires at all.

**Rationale:** without it two vehicles whose *actual* occupancies overlap can both be granted, because their *predicted* ones did not — a silent conflict that surfaces only as a collision.

**Trade-off:** reservations are more conservative, so the denial rate rises. That is the correct direction to err for a safety claim, and measured throughput went up rather than down, because vehicles no longer lose their slots to drift.

---

### 5.7 Predicting Arrival with Acceleration

**Chosen:** arrival time is computed from a kinematic model — accelerate at the vehicle type's rate up to cruise speed, then hold — rather than `distance / speed`.

**Rationale:** the constant-speed form is badly wrong in the case that matters most. A vehicle held at a stop line starts from rest, so dividing distance by its target speed promises an arrival it cannot make. It then misses its slot, cancels, re-requests, and misses again — a livelock that leaves a queue permanently stationary. This was observed as a total gridlock of the baseline runs before the model was corrected.

---

### 5.8 Pre-emption, and the Vehicle That Cannot Yield

`PriorityPolicy` lets emergency traffic take tiles already reserved by ordinary
traffic. Two rules make that safe, and both were arrived at by finding the ways
it is not.

**The policy names who is displaced; it does not displace them.** `evaluate()`
is handed the table to read, not to rewrite. It returns a grant carrying
`preempted_vehicle_ids`, and `IntersectionManager` performs the release through
`ReservationTable.reserve_displacing()`, which frees the displaced vehicles and
reserves for the requester under one lock — all or nothing. Releasing first and
reserving second as two steps meant a failed reservation left the displaced
vehicles holding nothing while the requester was denied.

**A vehicle that has entered the junction is never displaced.** It cannot stop,
so taking its tiles puts two vehicles in one space — the exact hazard the
feature must not create. `mark_committed()` records the moment a vehicle enters,
and the policy refuses to displace anyone on that list at any priority.

The subtlety is entirely in *when* commitment is recorded, and three separate
windows had to be closed:

| Window | Why it opened |
|---|---|
| Status vs. position | Commitment was noted from the `CLEARING` handler, but both drivers set `CLEARING` *after* the agent ticks — so a vehicle physically inside was still `GRANTED`, and displaceable, for a tick |
| Across agents in a tick | `ScenarioRunner` judges one agent's request before a later agent has ticked, so commitment is now recorded for every vehicle before any request is evaluated |
| The driver's own move | `MockDriver` puts a vehicle into the junction from inside that same loop, after the pre-pass — so commitment is re-checked once the driver has moved it |

In each case the failure looks identical from the outside: an emergency vehicle
is granted tiles belonging to a vehicle already crossing, and `on_preempted()`
correctly exempts that vehicle from stopping, so it keeps going on space it no
longer owns. The rule is only worth as much as the instant it is applied.

---

### 5.9 Baseline Implementation Strategy

**Chosen:** `WebsterBaseline` replaces `FIFOPolicy` in the `IntersectionManager` dependency injection. No SUMO traffic light API involved.

`WebsterBaseline.handle_request()` computes a cycle-based grant/deny purely in Python using Webster's formula. The ScenarioRunner is identical for AIM and baseline runs — only the injected handler changes.

**Under SimMock it also holds the tiles it grants.** A signal decides *when* a
vehicle may go; something else has to stop two of them occupying the same space
at once. In SUMO that is the simulator's own right-of-way, re-enabled for
baseline runs. SimMock has no such model — `set_simulator_right_of_way` only
stores a flag — so without the reservation network a mock green phase discharged
an unbounded number of vehicles through one junction simultaneously, while the
AIM arm of the same comparison was serialised by the table. The two arms were
not measuring the same junction. The signal is therefore given the network
wherever the simulator does not arbitrate, and the table then supplies physical
exclusion only: a vehicle refused there is refused for want of space, not green.

**It is calibrated with the demand one junction sees, not the network's.**
Webster's formula sizes a cycle for a single junction. Each spawned vehicle
crosses two of the ring's four junctions, so a junction receives half the spawn
rate — `ScenarioRunner.junction_demand_ratio` derives that from the spawn
blueprints and the topology rather than hard-coding it. Feeding the formula the
network-wide rate sized the cycle for every vehicle in the simulation: 51.0 s at
Saturated where 25.5 s is correct. Baseline delay scales with cycle length, so
the AIM-vs-signal comparison was being taken against a signal timed for twice
the traffic it was given.

**Alternative rejected:** Using SUMO's native TLS system for the baseline (set phase timings via `traci.trafficlight.setPhase()`). This would produce more realistic signal behavior but would make the baseline incomparable — SUMO's TLS model has different latency characteristics than the Python-level `WebsterBaseline`. Keeping both in Python ensures the comparison is controlled.

**Two rules make the Python controller behave like a signal rather than like a
reservation system, and both were arrived at by finding it did not.**

*The aspect is read on arrival, not on request.* A driver 50 m back who sees green
does not get to cross on it. Judging the request instead sent vehicles at a green
that had ended by the time they reached the line.

*A grant lasts until the green ends.* A signal does not withdraw right of way
from a driver stuck behind the queue — the queue discharges together, and whoever
is still short of the line when the light changes waits for the next cycle.
Expiring at the predicted arrival made every delayed vehicle cancel and
re-request, usually into red.

That deadline is carried in `ReservationGrant.valid_until`, alongside a
`confirmed_arrival_time` that still means what it means everywhere else: the
earliest moment the vehicle may enter. Overloading the arrival with the deadline
— which is how this was first written — parked every granted baseline vehicle
outside the junction until its own green had expired, because both drivers hold a
granted vehicle back until its confirmed arrival. The AIM side has no such
deadline and no such hold, so the delay and throughput figures the study compares
were measuring the overload as well as Webster's timing.

Together these were the difference between a baseline whose queues never cleared —
mean delay doubling with every doubling of run length, at a demand Webster's
formula puts at half capacity — and one that settles at 17.4 s at heavy demand
however long the run, within about 15% of Webster's analytic prediction. A
baseline is part of the experiment, and the check that matters is agreement with
theory rather than agreement with its own previous output.

---

## 6. Alternative Architectural Decisions

### 6.1 Centralised vs. Decentralised Management

Identical analysis as in CARLA architecture. Option A (centralised manager per intersection) is chosen for the same reasons: single source of truth, SOLID compliance, testability.

### 6.2 SUMO vs. CARLA

This is the primary platform decision for this revision.

| Dimension | CARLA | SUMO |
|---|---|---|
| Physics fidelity | Full 3D rigid-body + collision | 2D kinematic (Krauss model) |
| Sensor simulation | LIDAR, cameras, radar | None |
| macOS support | ❌ GPU + Ubuntu required | ✅ Native |
| Setup time | 3–4 days | 1 hour |
| Simulation speed | ~1× real-time | ~75× real-time (measured) |
| Purpose fit | AV perception + control | Traffic flow research |
| Academic validity | High (AV papers) | High (traffic engineering papers) |
| Non-AV vehicles | Modellable via sensors | Native SUMO actors |
| Collision detection | Physics-based | Via ReservationTable (tile overlap) |

**Decision:** SUMO is the correct platform for a traffic flow KPI study. The project's primary research question — "does AIM outperform fixed-signal timing at different traffic densities?" — is answered entirely by flow metrics (wait time, throughput, denial rate). CARLA's 3D physics and sensor simulation are irrelevant to these KPIs and add weeks of setup cost.

**Tradeoff acknowledged:** SUMO does not model non-autonomous vehicles via sensor detection, and cannot produce photorealistic visualizations. These are not requirements for this project's KPIs.

### 6.3 ISimInterface Abstraction

The interface abstraction between agent code and the simulator is a key architectural decision independent of which simulator sits behind it: it means the whole agent and protocol layer runs against `SimMock` with no simulator process, leaving `SumoAdapter` to be covered by a small set of integration tests that start a real SUMO.

---

## 7. SOLID Principles Mapping

| Principle | Implementation |
|---|---|
| **Single Responsibility** | `SumoAdapter` only translates TraCI calls. `SumoNetworkLoader` only loads topology from `.net.xml`. `ConflictDetector` only detects conflicts. `DataCollector` only records events. |
| **Open/Closed** | `IntersectionManager` accepts any `ISchedulingPolicy`. `make_topology_loader()` selects a loader from whether a SUMO network file was given, so a new topology source is a new `ITopologyLoader` and nothing else changes. |
| **Liskov Substitution** | `SumoAdapter` and `SimMock` are fully substitutable implementations of `ISimInterface`. `SumoNetworkLoader` and `MockTopologyLoader` are substitutable topology sources. `FIFOPolicy`, `PriorityPolicy` and `WebsterBaseline` are all valid `ISchedulingPolicy` implementations — with no emergency traffic present, `PriorityPolicy` makes every decision `FIFOPolicy` would. |
| **Interface Segregation** | `ISimInterface` covers only what agents need (14 methods). Agents do not depend on the full TraCI API surface. `ISchedulingPolicy` has one abstract method, `evaluate()`; `reset()`,
`forget()` and `mark_committed()` are optional hooks with no-op defaults, so a
policy that never displaces anyone implements none of them. |
| **Dependency Inversion** | `VehicleAgent` depends on `ISimInterface`, not `SumoAdapter`. `IntersectionManager` depends on `ISchedulingPolicy`, not `FIFOPolicy`. `ScenarioRunner` depends on `ISimInterface` — works identically with mock and live adapters. |

---

## 8. Edge Cases & Robustness

| Scenario | Detection | Response |
|---|---|---|
| **Late vehicle arrival** | `_check_late_arrival()` compares `sim_time` against the grant's deadline each tick — `valid_until` where the controller set one, otherwise `confirmed_arrival_time` + 0.5s | Send `ReservationCancel`, call `setSpeed(-1)` (return to SUMO model), reset to `IDLE`. Only if the release happened: a cancel with nothing to release leaves the vehicle where it was |
| **Vehicle reaches its destination** | `SumoDriver.vanished_vehicle_ids()`, from `traci.simulation.getArrivedIDList()` | Deregistered and its tiles released. SUMO removes such vehicles itself, so no clearance event will ever arrive — without this they leak into the agent registry and hold tiles for the rest of the run |
| **Vehicle never inserted** | Absent from the state cache; SUMO defers insertion while its lane is occupied | Skipped each tick until it appears. Subscriptions and commands are deferred to the step SUMO reports it as departed, since a vehicle that is not on the network cannot be addressed |
| **Ungranted vehicle nearing a junction** | `ISimulationDriver.distance_to_intersection()`, the same measure the request path uses, checked every tick while IDLE or DENIED | Held to a speed it can still stop from, reaching zero at the stop line (§5.5) |
| **Double reservation race** | `ReservationTable.reserve()` re-checks conflicts inside the lock after policy `evaluate()`, ignoring slots the requester itself holds — a vehicle re-planning its own crossing is not an obstacle to itself | Synthetic `DENY` with `reason=CONFLICT` returned; vehicle brakes and retries. The policy's record of the requester is dropped only if it holds nothing, so a live holder does not lose the priority pre-emption is decided from |
| **Tile expiry** | `manager.tick()` each tick, keyed off the simulation clock rather than the loop counter, through `TrajectoryPlanner.timestep_at()` | `release_expired()` purges reservations older than now, driven by an index of slots per tick so the cost is what expires rather than what is held. Using the loop counter would stop expiring anything from the second scenario onward; converting the clock with a bare `int(t / tick_duration)` named the wrong tick for roughly 40% of a run, since 0.05 has no exact binary representation |
| **Protocol state lost on refresh** | — | `WorldStateProvider` carries reservation status across a refresh. The live adapter rebuilds state objects from TraCI every tick; copying only observations would silently reset every vehicle to IDLE, so each would re-request a reservation it already held and be denied by its own grant |
| **Degenerate planning speed** | Tile occupancy is `length / speed`, which diverges as speed nears zero | Planning uses the speed the vehicle will cross at, not its current crawl, and occupancy is capped. Uncapped this builds millions of tile-time pairs and stalls the run |

---

## 9. KPI Definitions

All KPIs are evaluated per traffic density level and compared against the fixed-signal baseline. Identical to CARLA design — platform-independent.

| KPI | Definition | Unit | Target |
|---|---|---|---|
| **Mean wait time** | Average time from first `ReservationRequest` to entering intersection | seconds | < baseline at all densities |
| **P95 wait time** | 95th percentile wait time | seconds | < 2× mean |
| **Throughput** | Vehicles clearing a managed intersection per minute | veh/min | > baseline at light and moderate density |
| **Denial rate** | Denials / (grants + denials) | % | < 15% at moderate, < 40% at heavy |
| **Cancellation rate** | Cancellations / total requests | % | < 5% |
| **Collisions** | Most vehicles simultaneously in collision, from the simulator's own detector | peak count | 0 |

Collisions are read from SUMO via `traci.simulation.getCollidingVehiclesNumber()` rather
than inferred from the `ReservationTable`. That call reports a gauge — how many
vehicles are in collision at this instant — so the run keeps the peak rather than
a sum. Adding it up each tick counted one crash once per step it persisted, which
inflates a single event into a dozen. Checking the table would only confirm that
the protocol is self-consistent; the claim under test is that vehicles do not actually
hit each other, and only the simulator can answer that.

### Measured Results

A full grid — 4 densities × {AIM, fixed-signal}, 5 simulated minutes each — completes in
about 60 seconds of wall-clock time (roughly 75× real-time).

| Density | AIM mean wait | Baseline mean wait | AIM veh/min | Baseline veh/min | AIM denial rate |
|---|---|---|---|---|---|
| Light (200/hr) | 0.00s | 4.64s | 2.2 | 1.9 | 0.0% |
| Moderate (500/hr) | 0.25s | 4.80s | 4.9 | 2.3 | 7.2% |
| Heavy (900/hr) | 0.39s | 5.02s | 8.1 | 4.2 | 9.8% |
| Saturated (1200/hr) | 0.53s | 5.57s | 10.1 | 5.4 | 12.3% |

Collisions were zero in every AIM run and every baseline run.

**Why zero collisions is a meaningful result.** AIM runs with SUMO's right-of-way
disabled, so nothing but the reservation protocol prevents two vehicles from meeting
inside a junction. A control run — same network, same speed mode, no reservation
protocol at all — produces junction collisions at saturated density. The protocol is
what removes them.

### Baseline Comparison Method

Same `ScenarioRunner`, same density level, same spawn rate, same RNG seed, so both
controllers face the identical arrival sequence. Two things change between the runs, and
only two:

- the request handler — `FIFOPolicy` via `IntersectionNetwork` for AIM, `WebsterBaseline` for the baseline;
- who arbitrates junction entry — the protocol for AIM, the simulator for the baseline (§5.4).

Demand comes from the four fixed density levels, not from `TrafficVolumeConfig`; see
§3.3 for why, and for the calibrated run that uses the real dataset instead.

Webster's formula (unchanged):
```
C = (1.5L + 5) / (1 - Y)

where:
  L = total lost time per cycle (2s per phase × 4 phases = 8s)
  Y = sum of critical lane flow ratios (q/s for each phase)
  C = optimal cycle length in seconds
```

Results exported to `results/aim_results.csv` and `results/baseline_results.csv` with matplotlib comparison plots.

---

*Document version: 2.0 | Last updated: July 2026 | Platform: SUMO + TraCI*
